// =============================================================================
// Module:  wb_sf_router
// Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
// Description:
//   Hardware-Assisted "Receive, Store, and Forward" Delay-Tolerant Mesh (DTN)
//   & SIM-less Node Bring-Up Router for Off-Grid LTE D2D Sidelink & BLE Beacons.
//
//   Enables machine-to-machine, human-to-human, and SIM-less/basestation-less
//   node provisioning & bring-up when no LTE eNodeB or BLE central host exists:
//   - 8-Slot x 32-Byte On-Chip Circular Message Store (256 B hardware buffer)
//   - 16-Entry Hardware Duplicate Suppression Cache (prevents relay storms)
//   - Automatic Hop-Count TTL Decrement (`ttl > 1` -> forward with `ttl - 1`)
//   - Cross-Radio Forwarding Flags (`fwd_lte` & `fwd_ble` for LTE <-> BLE bridging)
//   - Dedicated SIM-less Node Bring-Up / Provisioning Frame Detector
//     (`magic == 16'h4255` "BU", works with zero Nano-SIM and zero eNodeB)
//
//   Compact 32-Byte On-Air Envelope (fits inside 1 BLE ADV_NONCONN_IND or LTE D2D burst):
//     Byte [0..1]   : Magic (0x4D53 = "MS" Mesh Msg, 0x4255 = "BU" Bring-Up)
//     Byte [2..3]   : Msg ID {src_id[7:0], seq_num[7:0]}
//     Byte [4]      : Dst Node ID (0xFF = broadcast, 0x01..0xFE = unicast)
//     Byte [5]      : {flags[3:0], ttl[3:0]}
//                       flags[0] = fwd_lte  (forward over LTE D2D Sidelink)
//                       flags[1] = fwd_ble  (forward over BLE Non-Conn Beacon)
//                       flags[2] = bringup  (SIM-less node provisioning frame)
//                       flags[3] = urgent   (high-priority SOS / machine alert)
//     Byte [6]      : {rx_radio[1:0], 1'b0, payload_len[4:0]} (0..20 bytes)
//     Byte [7]      : Reserved / Group ID
//     Byte [8..27]  : Up to 20 bytes Payload (text, telemetry, or bring-up config)
//     Byte [28..31] : Optional 32-bit Auth Tag / MAC (from wb_aes128)
//
//   Wishbone Register Map (Base 0x2000_0A00):
//     0x00 : CTRL        [0] enable, [1] auto_fwd_en, [2] allow_simless_bringup,
//                        [3] irq_en, [4] clear_store (W1P), [5] clear_seen (W1P)
//     0x04 : NODE_CFG    [7:0] local_node_id, [15:8] mesh_group_id,
//                        [16] node_provisioned (RO/RW)
//     0x08 : STATUS      [3:0] stored_count (0..8), [4] store_full, [5] store_empty,
//                        [6] last_was_dup, [7] bringup_rx_flag (W1C),
//                        [15:8] dup_drop_cnt, [23:16] fwd_ready_cnt
//     0x0C : IN_IDX      [4:0] Staging ingress byte index (0..31)
//     0x10 : IN_DATA     [7:0] Write byte into 32-byte ingress staging buffer (auto-inc)
//     0x14 : CMD         [0] commit_ingress (check dup -> store -> update seen cache),
//                        [1] pop_oldest_fwd (copy oldest stored msg to egress w/ TTL-1 & pop),
//                        [2] peek_oldest    (copy oldest stored msg to egress without pop)
//     0x18 : OUT_IDX     [4:0] Egress read byte index (0..31)
//     0x1C : OUT_DATA    [7:0] Read byte from 32-byte egress buffer (auto-inc)
//     0x20 : OUT_META    [3:0] new_ttl, [7:4] flags, [15:8] dst_id,
//                        [16] should_fwd_lte, [17] should_fwd_ble,
//                        [18] is_for_me, [19] is_bringup
// =============================================================================
`timescale 1ns/1ps

module wb_sf_router (
    input  wire        clk,
    input  wire        rst_n,

    // Wishbone Slave
    input  wire        wb_cyc_i,
    input  wire        wb_stb_i,
    input  wire        wb_we_i,
    input  wire [3:0]  wb_sel_i,
    input  wire [31:0] wb_adr_i,
    input  wire [31:0] wb_dat_i,
    output reg  [31:0] wb_dat_o,
    output reg         wb_ack_o,

    // Status & Interrupt
    output wire        node_provisioned_o,
    output reg         sf_irq_o
);

    localparam [15:0] MAGIC_MESH    = 16'h4D53; // "MS"
    localparam [15:0] MAGIC_BRINGUP = 16'h4255; // "BU"

    // Configuration registers
    reg        sf_en;
    reg        auto_fwd_en;
    reg        allow_simless_bu;
    reg        irq_en;
    reg [7:0]  local_node_id;
    reg [7:0]  mesh_group_id;
    reg        node_provisioned;

    assign node_provisioned_o = node_provisioned;

    // 8-Slot x 32-Byte Circular Message Store (256 bytes = 2048 bits)
    reg [7:0]  store_mem [0:255];
    reg [2:0]  wr_slot;
    reg [2:0]  rd_slot;
    reg [3:0]  stored_cnt;

    wire store_full  = (stored_cnt == 4'd8);
    wire store_empty = (stored_cnt == 4'd0);

    // 16-Entry Hardware Duplicate Suppression Cache ({src_id, seq_num})
    reg [15:0] seen_id    [0:15];
    reg [15:0] seen_valid;
    reg [3:0]  seen_ptr;

    // 32-Byte Ingress & Egress Staging Buffers
    reg [7:0]  in_buf  [0:31];
    reg [7:0]  out_buf [0:31];
    reg [4:0]  in_idx;
    reg [4:0]  out_idx;

    // Telemetry & Egress Metadata
    reg        last_was_dup;
    reg        bringup_rx_flag;
    reg [7:0]  dup_drop_cnt;
    reg [7:0]  fwd_ready_cnt;
    reg [31:0] out_meta;

    // Ingress header field extraction
    wire [15:0] in_magic  = {in_buf[0], in_buf[1]};
    wire [15:0] in_msgid  = {in_buf[2], in_buf[3]};
    wire [7:0]  in_dst    = in_buf[4];
    wire [3:0]  in_flags  = in_buf[5][7:4];
    wire [3:0]  in_ttl    = in_buf[5][3:0];
    wire        in_is_bu  = (in_magic == MAGIC_BRINGUP) || in_flags[2];
    wire        in_valid_magic = (in_magic == MAGIC_MESH) || (in_magic == MAGIC_BRINGUP);

    // Parallel 16-entry combinational duplicate match (explicit wires -> 0 lint warnings)
    wire dup_m0  = seen_valid[0]  && (seen_id[0]  == in_msgid);
    wire dup_m1  = seen_valid[1]  && (seen_id[1]  == in_msgid);
    wire dup_m2  = seen_valid[2]  && (seen_id[2]  == in_msgid);
    wire dup_m3  = seen_valid[3]  && (seen_id[3]  == in_msgid);
    wire dup_m4  = seen_valid[4]  && (seen_id[4]  == in_msgid);
    wire dup_m5  = seen_valid[5]  && (seen_id[5]  == in_msgid);
    wire dup_m6  = seen_valid[6]  && (seen_id[6]  == in_msgid);
    wire dup_m7  = seen_valid[7]  && (seen_id[7]  == in_msgid);
    wire dup_m8  = seen_valid[8]  && (seen_id[8]  == in_msgid);
    wire dup_m9  = seen_valid[9]  && (seen_id[9]  == in_msgid);
    wire dup_m10 = seen_valid[10] && (seen_id[10] == in_msgid);
    wire dup_m11 = seen_valid[11] && (seen_id[11] == in_msgid);
    wire dup_m12 = seen_valid[12] && (seen_id[12] == in_msgid);
    wire dup_m13 = seen_valid[13] && (seen_id[13] == in_msgid);
    wire dup_m14 = seen_valid[14] && (seen_id[14] == in_msgid);
    wire dup_m15 = seen_valid[15] && (seen_id[15] == in_msgid);

    wire is_dup_hit = dup_m0  | dup_m1  | dup_m2  | dup_m3  |
                      dup_m4  | dup_m5  | dup_m6  | dup_m7  |
                      dup_m8  | dup_m9  | dup_m10 | dup_m11 |
                      dup_m12 | dup_m13 | dup_m14 | dup_m15;

    // Egress read byte wire (avoids Verilog-2001 array sensitivity warning)
    wire [7:0] out_byte_rd = out_buf[out_idx];

    // Copy helper FSM (1 cycle commit/pop via 32-byte indexed copy)
    localparam [1:0] OP_IDLE   = 2'd0;
    localparam [1:0] OP_STORE  = 2'd1;
    localparam [1:0] OP_LOAD   = 2'd2;

    reg [1:0]  op_state;
    reg [4:0]  op_cnt;
    reg        op_pop_after;
    reg [2:0]  op_slot;

    wire [7:0] store_rd_byte = store_mem[{op_slot, op_cnt}];
    wire req = wb_cyc_i && wb_stb_i && !wb_ack_o;

    // Combinational metadata decode during egress load
    wire [15:0] rd_magic_w = {store_mem[{rd_slot, 5'd0}], store_mem[{rd_slot, 5'd1}]};
    wire [7:0]  rd_dst_b   = store_mem[{rd_slot, 5'd4}];
    wire [3:0]  rd_flags_n = store_mem[{rd_slot, 5'd5}][7:4];
    wire [3:0]  rd_ttl_n   = store_mem[{rd_slot, 5'd5}][3:0];
    wire [3:0]  rd_new_ttl = (rd_ttl_n > 4'd0) ? (rd_ttl_n - 4'd1) : 4'd0;
    wire        rd_for_me  = (rd_dst_b == 8'hFF) || (rd_dst_b == local_node_id);
    wire        rd_is_bu   = (rd_magic_w == MAGIC_BRINGUP) || rd_flags_n[2];
    wire        rd_can_fwd = auto_fwd_en && (rd_ttl_n > 4'd1) &&
                             ((rd_dst_b == 8'hFF) || (rd_dst_b != local_node_id));

    integer k;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sf_en            <= 1'b1;
            auto_fwd_en      <= 1'b1;
            allow_simless_bu <= 1'b1;
            irq_en           <= 1'b0;
            local_node_id    <= 8'h00; // Unprovisioned until SIM-less bring-up or FW config
            mesh_group_id    <= 8'h00;
            node_provisioned <= 1'b0;
            wr_slot          <= 3'd0;
            rd_slot          <= 3'd0;
            stored_cnt       <= 4'd0;
            seen_valid       <= 16'd0;
            seen_ptr         <= 4'd0;
            in_idx           <= 5'd0;
            out_idx          <= 5'd0;
            last_was_dup     <= 1'b0;
            bringup_rx_flag  <= 1'b0;
            dup_drop_cnt     <= 8'd0;
            fwd_ready_cnt    <= 8'd0;
            out_meta         <= 32'd0;
            op_state         <= OP_IDLE;
            op_cnt           <= 5'd0;
            op_pop_after     <= 1'b0;
            op_slot          <= 3'd0;
            sf_irq_o         <= 1'b0;
            wb_dat_o         <= 32'd0;
            wb_ack_o         <= 1'b0;
            for (k = 0; k < 16; k = k + 1)
                seen_id[k] <= 16'd0;
            for (k = 0; k < 32; k = k + 1) begin
                in_buf[k]  <= 8'd0;
                out_buf[k] <= 8'd0;
            end
        end else begin
            sf_irq_o <= 1'b0;
            wb_ack_o <= req;

            // Internal 32-cycle Store / Egress Load Copy Engine
            case (op_state)
                OP_STORE: begin
                    store_mem[{op_slot, op_cnt}] <= in_buf[op_cnt];
                    if (op_cnt == 5'd31) begin
                        wr_slot    <= wr_slot + 3'd1;
                        stored_cnt <= stored_cnt + 4'd1;
                        if (in_ttl > 4'd1)
                            fwd_ready_cnt <= fwd_ready_cnt + 8'd1;
                        if (irq_en)
                            sf_irq_o <= 1'b1;
                        op_state <= OP_IDLE;
                    end else begin
                        op_cnt <= op_cnt + 5'd1;
                    end
                end

                OP_LOAD: begin
                    // Decrement TTL in byte 5 as it moves to egress buffer!
                    if (op_cnt == 5'd5)
                        out_buf[5] <= {store_rd_byte[7:4],
                                       (store_rd_byte[3:0] > 4'd0) ? (store_rd_byte[3:0] - 4'd1) : 4'd0};
                    else
                        out_buf[op_cnt] <= store_rd_byte;

                    if (op_cnt == 5'd31) begin
                        if (op_pop_after && !store_empty) begin
                            rd_slot    <= rd_slot + 3'd1;
                            stored_cnt <= stored_cnt - 4'd1;
                        end
                        out_idx  <= 5'd0;
                        op_state <= OP_IDLE;
                    end else begin
                        op_cnt <= op_cnt + 5'd1;
                    end
                end

                default: ;
            endcase

            // Wishbone Register Interface
            if (req) begin
                if (wb_we_i) begin
                    case (wb_adr_i[5:2])
                        4'h0: begin
                            sf_en            <= wb_dat_i[0];
                            auto_fwd_en      <= wb_dat_i[1];
                            allow_simless_bu <= wb_dat_i[2];
                            irq_en           <= wb_dat_i[3];
                            if (wb_dat_i[4]) begin
                                wr_slot       <= 3'd0;
                                rd_slot       <= 3'd0;
                                stored_cnt    <= 4'd0;
                                fwd_ready_cnt <= 8'd0;
                            end
                            if (wb_dat_i[5]) begin
                                seen_valid   <= 16'd0;
                                seen_ptr     <= 4'd0;
                                dup_drop_cnt <= 8'd0;
                            end
                        end
                        4'h1: begin
                            local_node_id    <= wb_dat_i[7:0];
                            mesh_group_id    <= wb_dat_i[15:8];
                            node_provisioned <= wb_dat_i[16];
                        end
                        4'h2: begin
                            if (wb_dat_i[7]) bringup_rx_flag <= 1'b0;
                        end
                        4'h3: in_idx <= wb_dat_i[4:0];
                        4'h4: begin
                            in_buf[in_idx] <= wb_dat_i[7:0];
                            in_idx         <= in_idx + 5'd1;
                        end
                        4'h5: begin
                            // CMD[0]: Commit ingress staging buffer into Store-and-Forward queue
                            if (wb_dat_i[0] && sf_en && (op_state == OP_IDLE)) begin
                                if (!in_valid_magic || in_ttl == 4'd0) begin
                                    last_was_dup <= 1'b0;
                                end else if (is_dup_hit) begin
                                    last_was_dup <= 1'b1;
                                    dup_drop_cnt <= dup_drop_cnt + 8'd1;
                                end else if (!store_full) begin
                                    last_was_dup         <= 1'b0;
                                    seen_id[seen_ptr]    <= in_msgid;
                                    seen_valid[seen_ptr] <= 1'b1;
                                    seen_ptr             <= seen_ptr + 4'd1;
                                    // Hardware SIM-less Bring-Up Provisioning detection
                                    if (in_is_bu && allow_simless_bu) begin
                                        bringup_rx_flag <= 1'b1;
                                        // Payload bytes [8]=assigned_node_id, [9]=mesh_group_id
                                        if (!node_provisioned && (in_dst == 8'hFF || in_dst == 8'h00)) begin
                                            local_node_id    <= in_buf[8];
                                            mesh_group_id    <= in_buf[9];
                                            node_provisioned <= 1'b1;
                                        end
                                    end
                                    op_slot  <= wr_slot;
                                    op_cnt   <= 5'd0;
                                    op_state <= OP_STORE;
                                end
                            end
                            // CMD[1] Pop oldest to egress (w/ TTL-1), CMD[2] Peek without pop
                            else if ((wb_dat_i[1] || wb_dat_i[2]) && !store_empty && (op_state == OP_IDLE)) begin
                                out_meta <= {
                                    12'd0,
                                    rd_is_bu,
                                    rd_for_me,
                                    (rd_can_fwd && rd_flags_n[1]), // should_fwd_ble
                                    (rd_can_fwd && rd_flags_n[0]), // should_fwd_lte
                                    rd_dst_b,
                                    rd_flags_n,
                                    rd_new_ttl
                                };
                                op_slot      <= rd_slot;
                                op_cnt       <= 5'd0;
                                op_pop_after <= wb_dat_i[1];
                                op_state     <= OP_LOAD;
                            end
                        end
                        4'h6: out_idx <= wb_dat_i[4:0];
                        default: ;
                    endcase
                end else begin
                    case (wb_adr_i[5:2])
                        4'h0: wb_dat_o <= {28'd0, irq_en, allow_simless_bu, auto_fwd_en, sf_en};
                        4'h1: wb_dat_o <= {15'd0, node_provisioned, mesh_group_id, local_node_id};
                        4'h2: wb_dat_o <= {7'd0, (op_state != OP_IDLE), fwd_ready_cnt, dup_drop_cnt,
                                           bringup_rx_flag, last_was_dup, store_empty, store_full, stored_cnt};
                        4'h3: wb_dat_o <= {27'd0, in_idx};
                        4'h6: wb_dat_o <= {27'd0, out_idx};
                        4'h7: begin
                            wb_dat_o <= {24'd0, out_byte_rd};
                            out_idx  <= out_idx + 5'd1;
                        end
                        4'h8: wb_dat_o <= out_meta;
                        default: wb_dat_o <= 32'd0;
                    endcase
                end
            end
        end
    end

endmodule
