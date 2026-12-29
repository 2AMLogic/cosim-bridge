`timescale 1ns/10ps
// The clocked half of a first-order delta-sigma modulator: a 100 MHz clock
// and one flip-flop. `q` is the output bit and the 1-bit DAC's input.
// `above` is the comparator on the integrator, and reads as 0 while unknown.
module modulator(input above, output reg q);
    reg clk = 0;
    initial q = 0;
    always #5 clk = ~clk;
    always @(posedge clk) q <= (above === 1'b1);
endmodule
