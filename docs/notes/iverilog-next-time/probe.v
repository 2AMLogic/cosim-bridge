`timescale 1fs/1fs
module cosim_top;
    // The same staged input and read-write-sync handshake as the adapter.
    localparam COSIM_INPUT_PORTS = 1, COSIM_INOUT_PORTS = 0;
    reg cosim_stage0, cosim_in0, cosim_request, cosim_ready;
    reg [63:0] cosim_tick;
    reg q = 0;
    reg [255:0] line;
    integer rc;

    initial begin
        if ($test$plusargs("delay")) #11 q = 1;
        if ($test$plusargs("zero")) #0 q = 1;
        if ($test$plusargs("nba")) q <= 1;
        if ($test$plusargs("later_nba")) q <= #7 1;
    end

    always @(posedge cosim_in0)
        if ($test$plusargs("input")) q <= #5 1;

    initial begin
        rc = $fgets(line, 32'h80000000);
        while (line != "release\n") begin
            if (rc == 0 || $sscanf(line, "A %d %b", cosim_tick, cosim_stage0) != 2) $fatal;
            cosim_request = ~cosim_request;
            @(cosim_ready);
            $arm_next_time;
            $display("O %0d %b", $time, q);
            $display("R %0d", $time);
            $fflush();
            rc = $fgets(line, 32'h80000000);
        end
        $display("RELEASE %0d", $time);
    end

    final $display("END %0d %b", $time, q);
endmodule
