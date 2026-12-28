`timescale 1ns/10ps
// Drive the pin high until the capacitor reads 1, then low until it reads 0.
// `!==` also drives high while `sense` is still unknown, at start-up.
module oscillator(input sense, output drive);
    assign drive = (sense !== 1'b1);
endmodule
