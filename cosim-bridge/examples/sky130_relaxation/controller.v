`timescale 1ns/100ps
// Keep a capacitor between the receiver's two thresholds. `discharge` is the
// gate of a CMOS stage that inverts it: low pulls the capacitor up, high pulls
// it down. `sense` is the receiver's reading of the capacitor.
module window_controller(input sense, output reg discharge);
    initial discharge = 1'b0;
    always @(posedge sense) discharge = 1'b1;
    always @(negedge sense) discharge = 1'b0;
endmodule
