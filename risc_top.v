// rv32i_5stage_pipeline_core.v
// A compact RV32I (base integer) 5-stage pipelined processor core in synthesizable Verilog.
// Stages: IF, ID, EX, MEM, WB. Includes forwarding and load-use hazard stall.
// Supported instructions: LUI, AUIPC, JAL, JALR,
// BEQ, BNE, BLT, BGE, BLTU, BGEU, LOAD (LW), STORE (SW),
// OP-IMM (ADDI, ANDI, ORI, XORI, SLTI, SLTIU, SLLI, SRLI, SRAI),
// OP (ADD, SUB, AND, OR, XOR, SLT, SLTU, SLL, SRL, SRA).
// Memory: word-aligned LW/SW only (simplifies byte enables). You can extend easily.
//
// Notes:
// - Register x0 is hard-wired to zero.
// - Branch decision computed in EX stage; simple static not-taken prediction (i.e., flush on taken).
// - Synchronous instruction & data memories are provided for simulation; replace with real interfaces as needed.
// - Minimal CSR/ECALL/EBREAK/FENCE omitted.

`timescale 1ns/1ps

// ========================= Common defs =========================
`define XLEN 32

// Opcodes
`define OPC_LUI    7'b0110111
`define OPC_AUIPC  7'b0010111
`define OPC_JAL    7'b1101111
`define OPC_JALR   7'b1100111
`define OPC_BRANCH 7'b1100011
`define OPC_LOAD   7'b0000011
`define OPC_STORE  7'b0100011
`define OPC_OPIMM  7'b0010011
`define OPC_OP     7'b0110011

// Funct3
`define F3_BEQ  3'b000
`define F3_BNE  3'b001
`define F3_BLT  3'b100
`define F3_BGE  3'b101
`define F3_BLTU 3'b110
`define F3_BGEU 3'b111
`define F3_ADD  3'b000
`define F3_SLL  3'b001
`define F3_SLT  3'b010
`define F3_SLTU 3'b011
`define F3_XOR  3'b100
`define F3_SRL  3'b101
`define F3_OR   3'b110
`define F3_AND  3'b111

// Funct7
`define F7_SUB  7'b0100000
`define F7_SRA  7'b0100000
`define F7_STD  7'b0000000

// ========================= Utility modules =========================
module rv32_regfile(
  input              clk,
  input              we,
  input  [4:0]       raddr1,
  input  [4:0]       raddr2,
  input  [4:0]       waddr,
  input  [31:0]      wdata,
  output [31:0]      rdata1,
  output [31:0]      rdata2
);
  reg [31:0] regs[0:31];
  integer i;
  initial begin
    for (i=0; i<32; i=i+1) regs[i] = 32'b0;
  end
  // Read (asynchronous)
  assign rdata1 = (raddr1 == 5'd0) ? 32'b0 : regs[raddr1];
  assign rdata2 = (raddr2 == 5'd0) ? 32'b0 : regs[raddr2];
  // Write (synchronous)
  always @(posedge clk) begin
    if (we && (waddr != 5'd0)) begin
      regs[waddr] <= wdata;
    end
  end
endmodule

module imm_gen(
  input  [31:0] instr,
  output [31:0] imm_i,
  output [31:0] imm_s,
  output [31:0] imm_b,
  output [31:0] imm_u,
  output [31:0] imm_j
);
  assign imm_i = {{20{instr[31]}}, instr[31:20]};
  assign imm_s = {{20{instr[31]}}, instr[31:25], instr[11:7]};
  assign imm_b = {{19{instr[31]}}, instr[31], instr[7], instr[30:25], instr[11:8], 1'b0};
  assign imm_u = {instr[31:12], 12'b0};
  assign imm_j = {{11{instr[31]}}, instr[31], instr[19:12], instr[20], instr[30:21], 1'b0};
endmodule

module alu(
  input  [31:0] a,
  input  [31:0] b,
  input  [3:0]  alu_ctrl,  // see enc below
  output [31:0] y,
  output        br_eq,
  output        br_lt,
  output        br_ltu
);
  wire [31:0] addsub = alu_ctrl[3] ? (a - b) : (a + b);
  wire [31:0] sll    = a << b[4:0];
  wire [31:0] srl    = a >> b[4:0];
  wire [31:0] sra    = $signed(a) >>> b[4:0];
  wire [31:0] slt    = ($signed(a) < $signed(b)) ? 32'd1 : 32'd0;
  wire [31:0] sltu   = (a < b) ? 32'd1 : 32'd0;

  assign br_eq  = (a == b);
  assign br_lt  = ($signed(a) < $signed(b));
  assign br_ltu = (a < b);

  reg [31:0] res;
  always @* begin
    case (alu_ctrl[2:0])
      3'b000: res = addsub;                 // ADD/SUB
      3'b001: res = sll;                    // SLL
      3'b010: res = slt;                    // SLT
      3'b011: res = sltu;                   // SLTU
      3'b100: res = a ^ b;                  // XOR
      3'b101: res = (alu_ctrl[3] ? sra : srl); // SRL/SRA
      3'b110: res = a | b;                  // OR
      3'b111: res = a & b;                  // AND
      default: res = 32'b0;
    endcase
  end
  assign y = res;
endmodule

// ALU control encoding:
// [3] = 1 for SUB/SRA variants; 0 otherwise
// [2:0] maps funct3 directly (with exceptions above)
module alu_ctrl_unit(
  input  [6:0] opcode,
  input  [2:0] funct3,
  input  [6:0] funct7,
  output [3:0] alu_ctrl,
  output       use_pc_for_opa
);
  reg [3:0] c;
  reg       pc_a;
  always @* begin
    c    = 4'b0000;
    pc_a = 1'b0;
    case (opcode)
      `OPC_LUI:   begin c = 4'b0000; pc_a = 1'b0; end // y = B (handled via mux)
      `OPC_AUIPC: begin c = 4'b0000; pc_a = 1'b1; end // A=PC, y=PC + imm_u
      `OPC_JAL, `OPC_JALR: begin c = 4'b0000; pc_a = 1'b1; end // to compute PC+4 (handled separately); ALU may be used for PC+4
      `OPC_BRANCH: begin c = {1'b0, funct3}; pc_a = 1'b0; end
      `OPC_LOAD, `OPC_STORE, `OPC_OPIMM: begin
        case (funct3)
          `F3_SRL: c = (funct7==`F7_SRA) ? 4'b1101 : 4'b0101; // SRL/SRAI
          default: c = {1'b0, funct3};
        endcase
        pc_a = 1'b0;
      end
      `OPC_OP: begin
        case (funct3)
          `F3_ADD: c = (funct7==`F7_SUB) ? 4'b1000 : 4'b0000; // ADD/SUB
          `F3_SRL: c = (funct7==`F7_SRA) ? 4'b1101 : 4'b0101; // SRL/SRA
          default: c = {1'b0, funct3};
        endcase
        pc_a = 1'b0;
      end
      default: begin c = 4'b0000; pc_a = 1'b0; end
    endcase
  end
  assign alu_ctrl = c;
  assign use_pc_for_opa = pc_a;
endmodule

module main_control(
  input  [6:0] opcode,
  output       is_branch,
  output       is_jal,
  output       is_jalr,
  output       reg_we,
  output       mem_we,
  output       mem_re,
  output [1:0] wb_sel,   // 00: ALU, 01: Mem, 10: PC+4, 11: Imm/U for LUI
  output       opb_sel,  // 0: rs2, 1: imm (I/S/U/J)
  output [2:0] imm_sel   // 000:I 001:S 010:B 011:U 100:J
);
  reg [1:0] wb;
  reg [2:0] imm;
  reg       ob;
  reg       rwe, mwe, mre, br, j, jr;
  always @* begin
    // defaults
    br=0; j=0; jr=0; rwe=0; mwe=0; mre=0; wb=2'b00; ob=0; imm=3'b000;
    case (opcode)
      `OPC_LUI:   begin rwe=1; wb=2'b11; ob=1; imm=3'b011; end
      `OPC_AUIPC: begin rwe=1; wb=2'b00; ob=1; imm=3'b011; end
      `OPC_JAL:   begin rwe=1; wb=2'b10; j=1;  ob=1; imm=3'b100; end
      `OPC_JALR:  begin rwe=1; wb=2'b10; jr=1; ob=1; imm=3'b000; end
      `OPC_BRANCH:begin br=1;  ob=0; imm=3'b010; end
      `OPC_LOAD:  begin rwe=1; mre=1; wb=2'b01; ob=1; imm=3'b000; end
      `OPC_STORE: begin mwe=1; ob=1; imm=3'b001; end
      `OPC_OPIMM: begin rwe=1; wb=2'b00; ob=1; imm=3'b000; end
      `OPC_OP:    begin rwe=1; wb=2'b00; ob=0; imm=3'b000; end
      default: ;
    endcase
  end
  assign is_branch = br;
  assign is_jal    = j;
  assign is_jalr   = jr;
  assign reg_we    = rwe;
  assign mem_we    = mwe;
  assign mem_re    = mre;
  assign wb_sel    = wb;
  assign opb_sel   = ob;
  assign imm_sel   = imm;
endmodule

// Hazard detection unit: stalls on load-use hazard; handles branch/jump flush externally
module hazard_unit(
  input        id_ex_mem_re,
  input  [4:0] id_ex_rd,
  input  [4:0] if_id_rs1,
  input  [4:0] if_id_rs2,
  output       stall
);
  assign stall = id_ex_mem_re && ( (id_ex_rd!=5'd0) && ((id_ex_rd==if_id_rs1) || (id_ex_rd==if_id_rs2)) );
endmodule

// Forwarding unit: selects sources for EX stage operands
module forwarding_unit(
  input  [4:0] id_ex_rs1,
  input  [4:0] id_ex_rs2,
  input  [4:0] ex_mem_rd,
  input        ex_mem_reg_we,
  input  [4:0] mem_wb_rd,
  input        mem_wb_reg_we,
  output [1:0] fwd_a, // 00: ID/EX rs1, 01: MEM/WB, 10: EX/MEM
  output [1:0] fwd_b  // same for rs2
);
  reg [1:0] a,b;
  always @* begin
    // defaults
    a = 2'b00; b = 2'b00;
    // EX hazard
    if (ex_mem_reg_we && (ex_mem_rd!=5'd0) && (ex_mem_rd==id_ex_rs1)) a = 2'b10;
    if (ex_mem_reg_we && (ex_mem_rd!=5'd0) && (ex_mem_rd==id_ex_rs2)) b = 2'b10;
    // MEM hazard
    if (mem_wb_reg_we && (mem_wb_rd!=5'd0) && (mem_wb_rd==id_ex_rs1) && (a==2'b00)) a = 2'b01;
    if (mem_wb_reg_we && (mem_wb_rd!=5'd0) && (mem_wb_rd==id_ex_rs2) && (b==2'b00)) b = 2'b01;
  end
  assign fwd_a = a;
  assign fwd_b = b;
endmodule

// ========================= Simple synchronous memories =========================
module imem #(
  parameter ADDR_WIDTH = 12 // 4KB (word addressed via PC[ADDR_WIDTH+1:2])
)(
  input               clk,
  input      [31:0]   pc,
  output reg [31:0]   instr
);
  reg [31:0] rom[0:(1<<ADDR_WIDTH)-1];
  initial begin
    // Optionally load program: $readmemh("prog.hex", rom);
  end
  wire [ADDR_WIDTH-1:0] idx = pc[ADDR_WIDTH+1:2];
  always @(posedge clk) begin
    instr <= rom[idx];
  end
endmodule

module dmem #(
  parameter ADDR_WIDTH = 12 // 4KB
)(
  input               clk,
  input               mem_we,
  input               mem_re,
  input      [31:0]   addr,
  input      [31:0]   wdata,
  output reg [31:0]   rdata
);
  reg [31:0] ram[0:(1<<ADDR_WIDTH)-1];
  wire [ADDR_WIDTH-1:0] idx = addr[ADDR_WIDTH+1:2];
  always @(posedge clk) begin
    if (mem_we) ram[idx] <= wdata; // word store
    if (mem_re) rdata <= ram[idx]; // word load
  end
endmodule

// ========================= Top-level core =========================
module rv32i_core #(
  parameter IMEM_AW = 12,
  parameter DMEM_AW = 12
)(
  input clk,
  input resetn
);
  // ===== IF stage =====
  reg [31:0] pc, pc_next;
  wire [31:0] instr_f;

  imem #(IMEM_AW) IMEM(.clk(clk), .pc(pc), .instr(instr_f));

  // Branch/jump control from EX
  reg        flush;
  reg [31:0] redirect_pc;

  // IF/ID pipeline regs
  reg [31:0] if_id_pc, if_id_instr;

  // ===== ID stage =====
  wire [6:0] opcode_d = if_id_instr[6:0];
  wire [2:0] funct3_d = if_id_instr[14:12];
  wire [6:0] funct7_d = if_id_instr[31:25];
  wire [4:0] rd_d  = if_id_instr[11:7];
  wire [4:0] rs1_d = if_id_instr[19:15];
  wire [4:0] rs2_d = if_id_instr[24:20];

  wire is_branch_d, is_jal_d, is_jalr_d, reg_we_d, mem_we_d, mem_re_d, opb_sel_d;
  wire [1:0] wb_sel_d;
  wire [2:0] imm_sel_d;

  main_control CU(
    .opcode(opcode_d),
    .is_branch(is_branch_d), .is_jal(is_jal_d), .is_jalr(is_jalr_d),
    .reg_we(reg_we_d), .mem_we(mem_we_d), .mem_re(mem_re_d),
    .wb_sel(wb_sel_d), .opb_sel(opb_sel_d), .imm_sel(imm_sel_d)
  );

  wire [31:0] imm_i_d, imm_s_d, imm_b_d, imm_u_d, imm_j_d;
  imm_gen IG(.instr(if_id_instr), .imm_i(imm_i_d), .imm_s(imm_s_d), .imm_b(imm_b_d), .imm_u(imm_u_d), .imm_j(imm_j_d));

  wire [31:0] rs1_val_d, rs2_val_d;
  // WB stage signals for regfile writeback
  wire        reg_we_w;
  wire [4:0]  rd_w;
  wire [31:0] wb_data_w;

  rv32_regfile RF(
    .clk(clk), .we(reg_we_w), .raddr1(rs1_d), .raddr2(rs2_d), .waddr(rd_w), .wdata(wb_data_w),
    .rdata1(rs1_val_d), .rdata2(rs2_val_d)
  );

  // Choose immediate based on imm_sel_d
  reg [31:0] imm_d;
  always @* begin
    case (imm_sel_d)
      3'b000: imm_d = imm_i_d;
      3'b001: imm_d = imm_s_d;
      3'b010: imm_d = imm_b_d;
      3'b011: imm_d = imm_u_d;
      3'b100: imm_d = imm_j_d;
      default: imm_d = 32'b0;
    endcase
  end

  // ===== ID/EX pipeline regs =====
  reg [31:0] id_ex_pc, id_ex_rs1_val, id_ex_rs2_val, id_ex_imm;
  reg [4:0]  id_ex_rs1, id_ex_rs2, id_ex_rd;
  reg [6:0]  id_ex_opcode;
  reg [2:0]  id_ex_funct3;
  reg [6:0]  id_ex_funct7;
  reg        id_ex_is_branch, id_ex_is_jal, id_ex_is_jalr;
  reg        id_ex_reg_we, id_ex_mem_we, id_ex_mem_re, id_ex_opb_sel;
  reg [1:0]  id_ex_wb_sel;

  // Hazard detection (load-use)
  wire hazard_stall;
  hazard_unit HU(
    .id_ex_mem_re(id_ex_mem_re),
    .id_ex_rd(id_ex_rd),
    .if_id_rs1(rs1_d),
    .if_id_rs2(rs2_d),
    .stall(hazard_stall)
  );

  // ===== EX stage =====
  wire [3:0]  alu_ctrl_e;
  wire        use_pc_for_opa_e;
  alu_ctrl_unit ACU(
    .opcode(id_ex_opcode), .funct3(id_ex_funct3), .funct7(id_ex_funct7),
    .alu_ctrl(alu_ctrl_e), .use_pc_for_opa(use_pc_for_opa_e)
  );

  // Forwarding
  wire [1:0] fwd_a_sel, fwd_b_sel;
  forwarding_unit FU(
    .id_ex_rs1(id_ex_rs1), .id_ex_rs2(id_ex_rs2),
    .ex_mem_rd(ex_mem_rd), .ex_mem_reg_we(ex_mem_reg_we),
    .mem_wb_rd(mem_wb_rd), .mem_wb_reg_we(mem_wb_reg_we),
    .fwd_a(fwd_a_sel), .fwd_b(fwd_b_sel)
  );

  // EX/MEM and MEM/WB signals declared before use
  reg [31:0] ex_mem_alu_y, ex_mem_rs2_val_fwd;
  reg [4:0]  ex_mem_rd;
  reg        ex_mem_reg_we, ex_mem_mem_we, ex_mem_mem_re;
  reg [1:0]  ex_mem_wb_sel;
  reg [31:0] ex_mem_pc4;

  reg [31:0] mem_wb_rdata, mem_wb_alu_y, mem_wb_pc4;
  reg [4:0]  mem_wb_rd;
  reg        mem_wb_reg_we;
  reg [1:0]  mem_wb_wb_sel;

  // Operand forwarding muxes
  wire [31:0] fwd_from_ex_mem = ex_mem_alu_y;
  wire [31:0] fwd_from_mem_wb = wb_data_w;

  reg [31:0] opa_e, opb_e_raw, opb_e;
  always @* begin
    // rs1 path
    case (fwd_a_sel)
      2'b10: opa_e = fwd_from_ex_mem;
      2'b01: opa_e = fwd_from_mem_wb;
      default: opa_e = id_ex_rs1_val;
    endcase
    // rs2 path
    case (fwd_b_sel)
      2'b10: opb_e_raw = fwd_from_ex_mem;
      2'b01: opb_e_raw = fwd_from_mem_wb;
      default: opb_e_raw = id_ex_rs2_val;
    endcase
  end

  // Select A operand: PC for AUIPC/JAL/JALR sum; otherwise opa_e
  wire [31:0] alu_a = use_pc_for_opa_e ? id_ex_pc : opa_e;
  // Select B operand: imm vs rs2
  always @* begin
    opb_e = id_ex_opb_sel ? id_ex_imm : opb_e_raw;
  end

  wire [31:0] alu_y_e;
  wire br_eq_e, br_lt_e, br_ltu_e;
  alu ALU(.a(alu_a), .b(opb_e), .alu_ctrl(alu_ctrl_e), .y(alu_y_e), .br_eq(br_eq_e), .br_lt(br_lt_e), .br_ltu(br_ltu_e));

  // Branch decision
  wire take_branch = id_ex_is_branch && (
    (id_ex_funct3==`F3_BEQ  &&  br_eq_e)  ||
    (id_ex_funct3==`F3_BNE  && !br_eq_e)  ||
    (id_ex_funct3==`F3_BLT  &&  br_lt_e)  ||
    (id_ex_funct3==`F3_BGE  && !br_lt_e)  ||
    (id_ex_funct3==`F3_BLTU &&  br_ltu_e) ||
    (id_ex_funct3==`F3_BGEU && !br_ltu_e)
  );

  wire [31:0] pc_plus4_e = id_ex_pc + 32'd4;
  wire [31:0] branch_tgt  = id_ex_pc + id_ex_imm;
  wire [31:0] jal_tgt     = id_ex_pc + id_ex_imm;
  wire [31:0] jalr_tgt    = (opa_e + id_ex_imm) & ~32'd1;

  // ===== MEM stage =====
  wire [31:0] dmem_rdata;
  dmem #(DMEM_AW) DMEM(
    .clk(clk), .mem_we(ex_mem_mem_we), .mem_re(ex_mem_mem_re), .addr(ex_mem_alu_y), .wdata(ex_mem_rs2_val_fwd), .rdata(dmem_rdata)
  );

  // ===== WB stage =====
  assign wb_data_w = (mem_wb_wb_sel==2'b01) ? mem_wb_rdata :
                     (mem_wb_wb_sel==2'b10) ? mem_wb_pc4   :
                     (mem_wb_wb_sel==2'b11) ? mem_wb_alu_y /* used as LUI pass-through */ :
                                              mem_wb_alu_y; // default ALU
  assign reg_we_w = mem_wb_reg_we;
  assign rd_w     = mem_wb_rd;

  // ========================= Pipeline register updates =========================
  // PC update
  always @* begin
    if (flush) pc_next = redirect_pc;
    else       pc_next = pc + 32'd4;
  end

  // IF/ID write enable logic: stall on load-use
  wire if_id_we = ~hazard_stall;

  // ID/EX control: insert bubble on hazard_stall or flush
  wire id_ex_bubble = hazard_stall || flush;

  // EX stage generates branch/jump redirect and flush
  always @* begin
    flush = 1'b0;
    redirect_pc = 32'b0;
    if (take_branch) begin
      flush = 1'b1; redirect_pc = branch_tgt;
    end else if (id_ex_is_jal) begin
      flush = 1'b1; redirect_pc = jal_tgt;
    end else if (id_ex_is_jalr) begin
      flush = 1'b1; redirect_pc = jalr_tgt;
    end
  end

  // Sequential blocks
  always @(posedge clk) begin
    if (!resetn) begin
      pc <= 32'b0;
      if_id_pc <= 32'b0; if_id_instr <= 32'h00000013; // NOP = ADDI x0,x0,0

      // Clear ID/EX
      id_ex_pc <= 0; id_ex_rs1_val <= 0; id_ex_rs2_val <= 0; id_ex_imm <= 0;
      id_ex_rs1 <= 0; id_ex_rs2 <= 0; id_ex_rd <= 0; id_ex_opcode <= 0; id_ex_funct3 <= 0; id_ex_funct7 <= 0;
      id_ex_is_branch <= 0; id_ex_is_jal <= 0; id_ex_is_jalr <= 0; id_ex_reg_we <= 0; id_ex_mem_we <= 0; id_ex_mem_re <= 0; id_ex_opb_sel <= 0; id_ex_wb_sel <= 0;

      // Clear EX/MEM
      ex_mem_alu_y <= 0; ex_mem_rs2_val_fwd <= 0; ex_mem_rd <= 0; ex_mem_reg_we <= 0; ex_mem_mem_we <= 0; ex_mem_mem_re <= 0; ex_mem_wb_sel <= 0; ex_mem_pc4 <= 0;

      // Clear MEM/WB
      mem_wb_rdata <= 0; mem_wb_alu_y <= 0; mem_wb_pc4 <= 0; mem_wb_rd <= 0; mem_wb_reg_we <= 0; mem_wb_wb_sel <= 0;
    end else begin
      // PC
      if (!hazard_stall) pc <= pc_next;

      // IF/ID
      if (flush) begin
        if_id_pc    <= 32'b0; // value unused on flush
        if_id_instr <= 32'h00000013; // NOP
      end else if (if_id_we) begin
        if_id_pc    <= pc;
        if_id_instr <= instr_f;
      end

      // ID/EX
      if (id_ex_bubble) begin
        id_ex_pc <= 0; id_ex_rs1_val <= 0; id_ex_rs2_val <= 0; id_ex_imm <= 0;
        id_ex_rs1 <= 0; id_ex_rs2 <= 0; id_ex_rd <= 0; id_ex_opcode <= 0; id_ex_funct3 <= 0; id_ex_funct7 <= 0;
        id_ex_is_branch <= 0; id_ex_is_jal <= 0; id_ex_is_jalr <= 0; id_ex_reg_we <= 0; id_ex_mem_we <= 0; id_ex_mem_re <= 0; id_ex_opb_sel <= 0; id_ex_wb_sel <= 0;
      end else begin
        id_ex_pc <= if_id_pc;
        id_ex_rs1_val <= rs1_val_d;
        id_ex_rs2_val <= rs2_val_d;
        id_ex_imm <= imm_d;
        id_ex_rs1 <= rs1_d;
        id_ex_rs2 <= rs2_d;
        id_ex_rd  <= rd_d;
        id_ex_opcode <= opcode_d;
        id_ex_funct3 <= funct3_d;
        id_ex_funct7 <= funct7_d;
        id_ex_is_branch <= is_branch_d;
        id_ex_is_jal    <= is_jal_d;
        id_ex_is_jalr   <= is_jalr_d;
        id_ex_reg_we <= reg_we_d;
        id_ex_mem_we <= mem_we_d;
        id_ex_mem_re <= mem_re_d;
        id_ex_opb_sel <= opb_sel_d;
        id_ex_wb_sel  <= wb_sel_d;
      end

      // EX/MEM
      ex_mem_alu_y <= alu_y_e;
      // Forward rs2 (store data) after applying forwarding for B path raw (before imm select)
      ex_mem_rs2_val_fwd <= opb_e_raw; 
      ex_mem_rd <= id_ex_rd;
      ex_mem_reg_we <= id_ex_reg_we;
      ex_mem_mem_we <= id_ex_mem_we;
      ex_mem_mem_re <= id_ex_mem_re;
      ex_mem_wb_sel <= id_ex_wb_sel;
      ex_mem_pc4    <= pc_plus4_e;

      // MEM/WB
      mem_wb_rdata <= dmem_rdata;
      mem_wb_alu_y <= ex_mem_alu_y;
      mem_wb_pc4   <= ex_mem_pc4;
      mem_wb_rd    <= ex_mem_rd;
      mem_wb_reg_we<= ex_mem_reg_we;
      mem_wb_wb_sel<= ex_mem_wb_sel;
    end
  end
endmodule

// ========================= Simple SoC wrapper for sim =========================
// Instantiates the core with internal memories, exposes IMEM init task.
module rv32i_soc #(parameter IMEM_AW=12, DMEM_AW=12) (
  input clk,
  input resetn
);
  rv32i_core #(.IMEM_AW(IMEM_AW), .DMEM_AW(DMEM_AW)) CORE(
    .clk(clk), .resetn(resetn)
  );
endmodule

// ========================= Minimal testbench (optional) =========================
// Uncomment and adapt for simulation.
/*
module tb;
  reg clk=0, resetn=0;
  always #5 clk = ~clk; // 100MHz
  rv32i_core #(.IMEM_AW(12), .DMEM_AW(12)) DUT(.clk(clk), .resetn(resetn));
  initial begin
    // Load a simple program into IMEM
    $readmemh("prog.hex", DUT.IMEM.rom);
    resetn = 0; repeat(5) @(posedge clk);
    resetn = 1;
    repeat(2000) @(posedge clk);
    $finish;
  end
endmodule
*/
