module Final_project(
    input         CLOCK_50, 
    input  [17:0] SW,
    input  [3:0]  KEY,
    output [17:0] LEDR,
    output [8:0]  LEDG,
    output [6:0]  HEX0, HEX1, HEX2, HEX3, HEX4, HEX5, HEX6, HEX7
);
    wire cpu_clk;       
    wire in_reset = SW[0];


    button_debouncer db (
        .clk(CLOCK_50), 
        .button(KEY[0]), 
        .clean_out(cpu_clk)
    );


    assign LEDR      = SW;
    assign LEDG[0]   = ~KEY[0]; 
    assign LEDG[1]   = in_reset;
    assign LEDG[8:2] = 7'b0;

    wire [31:0] PC;
    wire [31:0] ALUResult;
    wire [31:0] W_SrcA, W_SrcB;

    Datapath_Single_cycle_Processor_RISC_V dut (
        .clk      (cpu_clk),    
        .in_reset (in_reset),
        .PC       (PC),
        .SrcA     (W_SrcA),
        .SrcB     (W_SrcB),
        .ALUResult(ALUResult)
    );


    hex7seg h0 (.bin(ALUResult[ 3: 0]), .seg(HEX0));
    hex7seg h1 (.bin(ALUResult[ 7: 4]), .seg(HEX1));
    hex7seg h2 (.bin(W_SrcB[3: 0]), .seg(HEX2));
    hex7seg h3 (.bin(W_SrcB[7:4]), .seg(HEX3));
    hex7seg h4 (.bin(W_SrcA[ 3: 0]), .seg(HEX4));
    hex7seg h5 (.bin(W_SrcA[ 7: 4]), .seg(HEX5));
    hex7seg h6 (.bin(PC[3: 0]), .seg(HEX6));
    hex7seg h7 (.bin(PC[7:4]), .seg(HEX7));
endmodule

module button_debouncer (
    input  clk,           
    input  button,      
    output reg clean_out  
);
    reg [19:0] counter;
    reg state;
    
    always @(posedge clk) begin
        if (button !== state && counter < 20'hFFFFF)
            counter <= counter + 1;
        else if (counter == 20'hFFFFF) begin
            state <= button;
            counter <= 0;
        end else
            counter <= 0;
    end


    reg old_state;
    always @(posedge clk) begin
        old_state <= state;
        clean_out <= (old_state == 1'b1 && state == 1'b0); 
    end
endmodule

module hex7seg(
    input  [3:0] bin,
    output reg [6:0] seg
);
    always @(*) begin
        case (bin)
            4'h0: seg = 7'b1000000;
            4'h1: seg = 7'b1111001;
            4'h2: seg = 7'b0100100;
            4'h3: seg = 7'b0110000;
            4'h4: seg = 7'b0011001;
            4'h5: seg = 7'b0010010;
            4'h6: seg = 7'b0000010;
            4'h7: seg = 7'b1111000;
            4'h8: seg = 7'b0000000;
            4'h9: seg = 7'b0010000;
            4'hA: seg = 7'b0001000;
            4'hB: seg = 7'b0000011;
            4'hC: seg = 7'b1000110;
            4'hD: seg = 7'b0100001;
            4'hE: seg = 7'b0000110;
            4'hF: seg = 7'b0001110;
            default: seg = 7'b1111111;
        endcase
    end
endmodule

`define ALU_NONE                          5'b00000
`define ALU_SHIFTL                        5'b00001
`define ALU_SHIFTR                        5'b00010
`define ALU_SHIFTR_ARITH                  5'b00011
`define ALU_ADD                           5'b00100
`define ALU_SUB                           5'b00110
`define ALU_AND                           5'b00111
`define ALU_OR                            5'b01000
`define ALU_XOR                           5'b01001
`define ALU_LESS_THAN                     5'b01010
`define ALU_LESS_THAN_SIGNED              5'b01011
`define ALU_GREATER_THAN_OR_EQUAL         5'b01100
`define ALU_GREATER_THAN_OR_EQUAL_SIGNED  5'b01101
`define ALU_EQUAL                         5'b01110
`define ALU_NOT_EQUAL                     5'b01111
`define ALU_LOAD_UPPER                    5'b10000

module Datapath_Single_cycle_Processor_RISC_V(
    input        clk,
    input        in_reset,
    output [31:0] PC,
	 output  [31:0] SrcA,
	 output  [31:0] SrcB,
    output [31:0] ALUResult
);
    wire  [2:0]  ImmSrc;
    wire         PCSrc;
    wire         RegWrite, ALUSrc, MemWrite, UIPC_add, JumpR, jump, branch;

    wire  [31:0] PCPlus4, PCNext, Instr;
    wire  [31:0] SrcA_rf, WriteData, ImmExt, ReadData;
	 
    wire  [1:0]  ResultSrc;
    wire  [4:0]  ALUControl;
    wire  [31:0] Result;

    wire [31:0] PCTarget_branch_jal = PC + ImmExt;
    wire [31:0] PCTarget_jalr       = (SrcA_rf + ImmExt) & ~32'd1;
    wire [31:0] PCTarget            = JumpR ? PCTarget_jalr : PCTarget_branch_jal;

    assign PCSrc = (branch & ALUResult[0]) | jump;

    PC_adder    C4(.PC_now(PC), .PC_next(PCPlus4));
    mux2_1      C1(.sel(PCSrc), .in1(PCPlus4), .in2(PCTarget), .mux_out(PCNext));
    holding_reg C2(.output_data(PC), .input_data(PCNext), .clk(clk), .reset(in_reset));

    Instruction_Memory C3(.read_address(PC), .instruction(Instr));

    Control_Unit C12(
        .opcode   (Instr[6:0]),
        .funct3   (Instr[14:12]),
        .funct7   (Instr[31:25]),
        .UIPC_add (UIPC_add),
        .JumpR    (JumpR),
        .jump     (jump),
        .branch   (branch),
        .RegWrite (RegWrite),
        .MemWrite (MemWrite),
        .ALUSrc   (ALUSrc),
        .resultSrc(ResultSrc),
        .ALUCtrl  (ALUControl),
        .ImmSrc   (ImmSrc)
    );

    wire RegWrite_g = RegWrite & ~in_reset;
    wire MemWrite_g = MemWrite & ~in_reset;

    Register_File C5(
        .clk        (clk),
        .reset      (in_reset),
        .read_addr_1(Instr[19:15]),
        .read_addr_2(Instr[24:20]),
        .write_addr (Instr[11:7]),
        .read_data_1(SrcA_rf),
        .read_data_2(WriteData),
        .write_data (Result),
        .RegWrite   (RegWrite_g)
    );

    extend C6(.ImmSrc(ImmSrc), .Imm(Instr[31:7]), .ImmExt(ImmExt));

    assign SrcA = UIPC_add ? PC : SrcA_rf;

    mux2_1 C8(.sel(ALUSrc), .in1(WriteData), .in2(ImmExt), .mux_out(SrcB));

    alu C9(.alu_op_i(ALUControl), .alu_a_i(SrcA), .alu_b_i(SrcB), .alu_p_o(ALUResult));

    Data_Memory C10(
        .clk       (clk),
        .reset     (in_reset),
        .addr      (ALUResult),
        .write_data(WriteData),
        .read_data (ReadData),
        .MemWrite  (MemWrite_g)
    );

    mux3_1 C11(
        .sel(ResultSrc),
        .in1(ALUResult),
        .in2(ReadData),
        .in3(PCPlus4),
        .mux_out(Result)
    );
endmodule

module PC_adder (
    input  [31:0] PC_now,
    output [31:0] PC_next
);
    assign PC_next = PC_now + 32'd4;
endmodule

module Instruction_Memory (
    input  [31:0] read_address,
    output [31:0] instruction
);
    reg [31:0] Imemory [0:255];
    integer k;

    assign instruction = Imemory[read_address[31:2]];

    initial begin
        // Initialize to 0
        for (k=0; k<256; k=k+1) Imemory[k] = 32'b0;



        // PC 0: addi x1, x0, 15  (x1 = 0x0000000F)
        // Loads pattern 0000...1111
        Imemory[0] = 32'b000000001111_00000_000_00001_0010011;

        // PC 4: addi x2, x0, 240 (x2 = 0x000000F0)
        // Loads pattern 1111...0000
        Imemory[1] = 32'b000011110000_00000_000_00010_0010011;

        // PC 8: or x3, x1, x2    (x3 = 0x000000FF)
        // Tests ALU "OR". Result should be 255 (0xFF).
        Imemory[2] = 32'b0000000_00010_00001_110_00011_0110011;

        // PC 12: and x4, x1, x2  (x4 = 0x00000000)
        // Tests ALU "AND". Result should be 0 because 0F & F0 have no overlapping bits.
        Imemory[3] = 32'b0000000_00010_00001_111_00100_0110011;

        // PC 16: sub x5, x1, x2  (x5 = 15 - 240 = -225)
        // Tests ALU "SUB". Result is negative (0xFFFFFF1F in 32-bit hex).
        Imemory[4] = 32'b0100000_00010_00001_000_00101_0110011;

        // PC 20: slti x6, x5, 0  (Is x5 < 0?)
        // Tests ALU "LESS_THAN_SIGNED".
        // Since x5 is -225, this is TRUE. x6 should become 1.
        Imemory[5] = 32'b000000000000_00101_010_00110_0010011;

        // PC 24: beq x6, x0, 2 (Offset 2 -> Jump to PC 32 if x6 == 0)
        // Tests "BEQ".
        // If x6 is 1 (Success), we do NOT take the branch. We fall through.
        // If x6 is 0 (Fail), we jump to the loop at PC 32.
        Imemory[6] = 32'b0000000_00000_00110_000_01000_1100011;

        // PC 28: addi x7, x0, 1  (x7 = 1)
        // SUCCESS MARKER. If you see x7 = 1, the test passed.
        Imemory[7] = 32'b000000000001_00000_000_00111_0010011;

        // PC 32: beq x0, x0, 0 (Infinite Loop)
        // Stops the program here.
        Imemory[8] = 32'b0000000_00000_00000_000_00000_1100011;
    end
endmodule
module holding_reg #(
    parameter N = 32
)(
    output [N-1:0] output_data,
    input  [N-1:0] input_data,
    input          clk,
    input          reset
);
    reg [N-1:0] content;

    always @(posedge clk or posedge reset) begin
        if (reset) content <= {N{1'b0}};
        else       content <= input_data;
    end

    assign output_data = content;
endmodule

module mux2_1 (
    input        sel,
    input  [31:0] in1,
    input  [31:0] in2,
    output [31:0] mux_out
);
    assign mux_out = sel ? in2 : in1;
endmodule

module mux3_1 (
    input  [1:0]  sel,
    input  [31:0] in1,
    input  [31:0] in2,
    input  [31:0] in3,
    output [31:0] mux_out
);
    assign mux_out = (sel == 2'b00) ? in1 :
                     (sel == 2'b01) ? in2 :
                     (sel == 2'b10) ? in3 : in1;
endmodule

module alu
(
    input  [  4:0]  alu_op_i,
    input  [ 31:0]  alu_a_i,
    input  [ 31:0]  alu_b_i,
    output [ 31:0]  alu_p_o
);
    reg [31:0]      result_r;

    reg [31:16]     shift_right_fill_r;
    reg [31:0]      shift_right_1_r;
    reg [31:0]      shift_right_2_r;
    reg [31:0]      shift_right_4_r;
    reg [31:0]      shift_right_8_r;

    reg [31:0]      shift_left_1_r;
    reg [31:0]      shift_left_2_r;
    reg [31:0]      shift_left_4_r;
    reg [31:0]      shift_left_8_r;

    wire [31:0]     sub_res_w = alu_a_i - alu_b_i;

    function [0:0] greater_than_signed(input  [31:0] x,y);
        reg [31:0] v;
        begin
            v = (y - x);
            if (x[31] != y[31])
                greater_than_signed = y[31];
            else
                greater_than_signed = v[31];
        end
    endfunction

    always @(*) begin
        shift_right_fill_r = 16'b0;
        shift_right_1_r = 32'b0;
        shift_right_2_r = 32'b0;
        shift_right_4_r = 32'b0;
        shift_right_8_r = 32'b0;

        shift_left_1_r = 32'b0;
        shift_left_2_r = 32'b0;
        shift_left_4_r = 32'b0;
        shift_left_8_r = 32'b0;

        case (alu_op_i)
            `ALU_SHIFTL: begin
                shift_left_1_r = (alu_b_i[0]) ? {alu_a_i[30:0],1'b0} : alu_a_i;
                shift_left_2_r = (alu_b_i[1]) ? {shift_left_1_r[29:0],2'b00} : shift_left_1_r;
                shift_left_4_r = (alu_b_i[2]) ? {shift_left_2_r[27:0],4'b0000} : shift_left_2_r;
                shift_left_8_r = (alu_b_i[3]) ? {shift_left_4_r[23:0],8'b0} : shift_left_4_r;
                result_r       = (alu_b_i[4]) ? {shift_left_8_r[15:0],16'b0} : shift_left_8_r;
            end

            `ALU_SHIFTR, `ALU_SHIFTR_ARITH: begin
                if (alu_a_i[31] && alu_op_i == `ALU_SHIFTR_ARITH)
                    shift_right_fill_r = 16'hFFFF;
                else
                    shift_right_fill_r = 16'h0000;

                shift_right_1_r = (alu_b_i[0]) ? {shift_right_fill_r[31], alu_a_i[31:1]} : alu_a_i;
                shift_right_2_r = (alu_b_i[1]) ? {shift_right_fill_r[31:30], shift_right_1_r[31:2]} : shift_right_1_r;
                shift_right_4_r = (alu_b_i[2]) ? {shift_right_fill_r[31:28], shift_right_2_r[31:4]} : shift_right_2_r;
                shift_right_8_r = (alu_b_i[3]) ? {shift_right_fill_r[31:24], shift_right_4_r[31:8]} : shift_right_4_r;
                result_r        = (alu_b_i[4]) ? {shift_right_fill_r[31:16], shift_right_8_r[31:16]} : shift_right_8_r;
            end

            `ALU_ADD:  result_r = alu_a_i + alu_b_i;
            `ALU_SUB:  result_r = sub_res_w;
            `ALU_AND:  result_r = alu_a_i & alu_b_i;
            `ALU_OR:   result_r = alu_a_i | alu_b_i;
            `ALU_XOR:  result_r = alu_a_i ^ alu_b_i;

            `ALU_LESS_THAN: result_r = (alu_a_i < alu_b_i) ? 32'h1 : 32'h0;
            `ALU_GREATER_THAN_OR_EQUAL: result_r = (alu_a_i >= alu_b_i) ? 32'h1 : 32'h0;

            `ALU_LESS_THAN_SIGNED: begin
                if (alu_a_i[31] != alu_b_i[31])
                    result_r = alu_a_i[31] ? 32'h1 : 32'h0;
                else
                    result_r = sub_res_w[31] ? 32'h1 : 32'h0;
            end

            `ALU_GREATER_THAN_OR_EQUAL_SIGNED: begin
                result_r = (greater_than_signed(alu_a_i, alu_b_i) | (alu_a_i == alu_b_i)) ? 32'h1 : 32'h0;
            end

            `ALU_EQUAL:     result_r = (alu_a_i == alu_b_i) ? 32'h1 : 32'h0;
            `ALU_NOT_EQUAL: result_r = (alu_a_i != alu_b_i) ? 32'h1 : 32'h0;

            `ALU_LOAD_UPPER: result_r = alu_b_i;

            default: result_r = alu_a_i + alu_b_i;
        endcase
    end

    assign alu_p_o = result_r;
endmodule

module Control_Unit (
    input  [6:0] opcode,
    input  [2:0] funct3,
    input  [6:0] funct7,
    output reg   UIPC_add,
    output reg   JumpR,
    output reg   jump,
    output reg   branch,
    output reg   RegWrite,
    output reg   MemWrite,
    output reg   ALUSrc,
    output reg [1:0] resultSrc,
    output reg [4:0] ALUCtrl,
    output reg [2:0] ImmSrc
);
    always @(*) begin
        UIPC_add  = 1'b0;
        JumpR     = 1'b0;
        jump      = 1'b0;
        branch    = 1'b0;
        RegWrite  = 1'b0;
        MemWrite  = 1'b0;
        ALUSrc    = 1'b0;
        resultSrc = 2'b00;
        ALUCtrl   = `ALU_NONE;
        ImmSrc    = 3'b000;

        case (opcode)
            7'b0110011: begin
                RegWrite  = 1;
                ALUSrc    = 0;
                resultSrc = 2'b00;
                if (funct7[5] && funct3 == 3'b000)      ALUCtrl = `ALU_SUB;
                else if(!funct7[5] && funct3 == 3'b000) ALUCtrl = `ALU_ADD;
                else if(!funct7[5] && funct3 == 3'b001) ALUCtrl = `ALU_SHIFTL;
                else if(!funct7[5] && funct3 == 3'b010) ALUCtrl = `ALU_LESS_THAN_SIGNED;
                else if(!funct7[5] && funct3 == 3'b011) ALUCtrl = `ALU_LESS_THAN;
                else if(!funct7[5] && funct3 == 3'b100) ALUCtrl = `ALU_XOR;
                else if(!funct7[5] && funct3 == 3'b101) ALUCtrl = `ALU_SHIFTR;
                else if( funct7[5] && funct3 == 3'b101) ALUCtrl = `ALU_SHIFTR_ARITH;
                else if(!funct7[5] && funct3 == 3'b110) ALUCtrl = `ALU_OR;
                else if(!funct7[5] && funct3 == 3'b111) ALUCtrl = `ALU_AND;
            end

            7'b0010011: begin
                RegWrite  = 1;
                ALUSrc    = 1;
                resultSrc = 2'b00;
                if (funct3 == 3'b000) begin ImmSrc = 3'b000; ALUCtrl = `ALU_ADD; end
                else if (funct3 == 3'b001) begin ImmSrc = 3'b101; ALUCtrl = `ALU_SHIFTL; end
                else if (funct3 == 3'b010) begin ImmSrc = 3'b000; ALUCtrl = `ALU_LESS_THAN_SIGNED; end
                else if (funct3 == 3'b011) begin ImmSrc = 3'b000; ALUCtrl = `ALU_LESS_THAN; end
                else if (funct3 == 3'b100) begin ImmSrc = 3'b000; ALUCtrl = `ALU_XOR; end
                else if (funct3 == 3'b101 && !funct7[5]) begin ImmSrc = 3'b101; ALUCtrl = `ALU_SHIFTR; end
                else if (funct3 == 3'b101 &&  funct7[5]) begin ImmSrc = 3'b101; ALUCtrl = `ALU_SHIFTR_ARITH; end
                else if (funct3 == 3'b110) begin ImmSrc = 3'b000; ALUCtrl = `ALU_OR; end
                else if (funct3 == 3'b111) begin ImmSrc = 3'b000; ALUCtrl = `ALU_AND; end
            end

            7'b0000011: begin
                RegWrite  = 1;
                ImmSrc    = 3'b000;
                ALUSrc    = 1;
                MemWrite  = 0;
                resultSrc = 2'b01;
                ALUCtrl   = `ALU_ADD;
            end

            7'b0100011: begin
                RegWrite  = 0;
                ImmSrc    = 3'b001;
                ALUSrc    = 1;
                MemWrite  = 1;
                resultSrc = 2'b00;
                ALUCtrl   = `ALU_ADD;
            end

            7'b1100011: begin
                RegWrite  = 0;
                ImmSrc    = 3'b010;
                ALUSrc    = 0;
                MemWrite  = 0;
                branch    = 1;
                case (funct3)
                    3'b000: ALUCtrl = `ALU_EQUAL;
                    3'b001: ALUCtrl = `ALU_NOT_EQUAL;
                    3'b100: ALUCtrl = `ALU_LESS_THAN_SIGNED;
                    3'b101: ALUCtrl = `ALU_GREATER_THAN_OR_EQUAL_SIGNED;
                    3'b110: ALUCtrl = `ALU_LESS_THAN;
                    3'b111: ALUCtrl = `ALU_GREATER_THAN_OR_EQUAL;
                    default: ALUCtrl = `ALU_NONE;
                endcase
            end

            7'b1101111: begin
                RegWrite  = 1;
                ImmSrc    = 3'b011;
                jump      = 1;
                resultSrc = 2'b10;
            end

            7'b1100111: begin
                RegWrite  = 1;
                ImmSrc    = 3'b000;
                jump      = 1;
                JumpR     = 1;
                resultSrc = 2'b10;
            end

            7'b0110111: begin
                RegWrite  = 1;
                ImmSrc    = 3'b100;
                ALUSrc    = 1;
                resultSrc = 2'b00;
                ALUCtrl   = `ALU_LOAD_UPPER;
            end

            7'b0010111: begin
                RegWrite  = 1;
                ImmSrc    = 3'b100;
                ALUSrc    = 1;
                UIPC_add  = 1;
                resultSrc = 2'b00;
                ALUCtrl   = `ALU_ADD;
            end

            default: begin
            end
        endcase
    end
endmodule

module Register_File (
    input         clk,
    input         reset,
    input  [4:0]  read_addr_1,
    input  [4:0]  read_addr_2,
    input  [4:0]  write_addr,
    input  [31:0] write_data,
    input         RegWrite,
    output reg [31:0] read_data_1,
    output reg [31:0] read_data_2
);
    reg [31:0] Regfile [0:31];
    integer k;

    always @(*) begin
        read_data_1 = (read_addr_1 == 0) ? 32'd0 : Regfile[read_addr_1];
        read_data_2 = (read_addr_2 == 0) ? 32'd0 : Regfile[read_addr_2];
    end

    always @(posedge clk or posedge reset) begin
        if (reset) begin
            for (k=0; k<32; k=k+1)
                Regfile[k] <= 32'd0;
        end else begin
            if (RegWrite && (write_addr != 0))
                Regfile[write_addr] <= write_data;
        end
    end
endmodule

module extend (
    input  [2:0]  ImmSrc,
    input  [24:0] Imm,
    output reg [31:0] ImmExt
);
    always @(*) begin
        case (ImmSrc)
            3'b000: ImmExt = {{20{Imm[24]}}, Imm[24:13]};
            3'b001: ImmExt = {{20{Imm[24]}}, Imm[24:18], Imm[4:0]};
            3'b010: ImmExt = {{20{Imm[24]}}, Imm[0], Imm[23:18], Imm[4:1], 1'b0};
            3'b011: ImmExt = {{12{Imm[24]}}, Imm[12:5], Imm[13], Imm[23:14], 1'b0};
            3'b100: ImmExt = {Imm[24:5], 12'b0};
            3'b101: ImmExt = {27'd0, Imm[17:13]};
            default: ImmExt = 32'd0;
        endcase
    end
endmodule

module Data_Memory (
    input         clk,
    input         reset,
    input  [31:0] addr,
    input  [31:0] write_data,
    output [31:0] read_data,
    input         MemWrite
);
    reg [31:0] DMemory [0:63];
    integer k;

    wire [5:0] word_addr = addr[31:2];

    assign read_data = DMemory[word_addr];

    always @(posedge clk or posedge reset) begin
        if (reset) begin
            for (k=0; k<64; k=k+1)
                DMemory[k] <= 32'd0;
        end else begin
            if (MemWrite)
                DMemory[word_addr] <= write_data;
        end
    end
endmodule