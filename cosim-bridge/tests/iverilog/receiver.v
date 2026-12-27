// A dual-threshold receiver with hysteresis, an inertial glitch filter and
// an X grace window, written for the Icarus Verilog comparison of
// `tests/iverilog.rs`. It is the digital half of a coupled run as an
// event-driven simulator sees it: the timing is the simulator's own, since
// the filter and the window are the gate delays of IEEE Std 1364-2005, which
// cancel a change the input no longer supports when it would take effect.
//
// vin is the input voltage in volts, sampled by the comparators whenever the
// testbench changes it. q is the output: x until the operating point, then
// the region of V0 at tick zero, as section 4.5 of the co-simulation contract
// orders, whatever the filter is.
`timescale 1fs/1fs

module hysteresis_receiver #(
    // The thresholds in volts: at or below VIL is low, at or above VIH is
    // high, and between them the output holds its level.
    parameter real VIL = 0.0,
    parameter real VIH = 1.0,
    // The operating point: the input voltage at tick zero.
    parameter real V0 = 0.0,
    // The glitch filter in femtoseconds: a change must stay supported this
    // long before it is shown.
    parameter integer T_GLITCH = 1,
    // The X grace window in femtoseconds: the output becomes x once the
    // input has stayed inside the band this long. -1 never shows x.
    parameter integer T_X_GRACE = -1
) (
    input real vin,
    output reg q
);
    wire in_high = vin >= VIH;
    wire in_low = vin <= VIL;
    wire in_band = !in_high && !in_low;

    // A region the comparators have held for T_GLITCH. A shorter excursion
    // is cancelled before it appears here.
    wire #(T_GLITCH) high_held = in_high;
    wire #(T_GLITCH) low_held = in_low;

    always @(posedge high_held) q <= 1'b1;
    always @(posedge low_held) q <= 1'b0;

    generate
        if (T_X_GRACE >= 0) begin : grace
            // A band the comparators have held for T_X_GRACE. Leaving the
            // band before then cancels the window; entering it again starts
            // a new one.
            wire #(T_X_GRACE) band_held = in_band;
            always @(posedge band_held) q <= 1'bx;
        end
    endgenerate

    initial q = V0 >= VIH ? 1'b1 : V0 <= VIL ? 1'b0 : 1'bx;
endmodule
