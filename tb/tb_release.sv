`timescale 1ns/1ps
module tb_release #(
    parameter integer N=768,
    parameter integer NSETS=2
);
    localparam integer NB=N/4, NV=24;
    logic i_clk=0, i_rst=1, i_mode_ntt=1, i_valid=0, i_ready=0;
    logic [63:0] i_data='0, o_data;
    logic o_ready, o_valid;
    ntt_core_v3 #(.N(N),.NSETS(NSETS)) dut (.*);
    always #5 i_clk=~i_clk;
    logic [15:0] inputs [0:NV*N-1];
    logic [11:0] golden [0:NV*N-1];
    logic [63:0] previous_data;
    bit previously_stalled, pause_output;
    bit stress, single, corrupt, tput;
    integer mode, count, sent, loaded, result_id, read_beat, write_beat;
    integer plan [0:255];
    integer first_input [0:255];
    integer driver_id, checked, cycle, completions, stalled, negative;
    integer min_latency [0:1], max_latency[0:1];
    integer measure_start, measure_end;
    integer peak, dir, index;
    logic [11:0] expected;

    always @(negedge i_clk) begin
        i_ready = !pause_output && (!stress || ((cycle % 13) >= 4 && (cycle % 113) >= 28));
    end
    always @(posedge i_clk) begin
        cycle = cycle + 1;
        if (i_rst) begin
            sent=0; loaded=0; result_id=0; read_beat=0; write_beat=0;
            previously_stalled=0;
        end else begin
            if (previously_stalled && (o_valid !== 1'b1 || o_data !== previous_data))
                $fatal(1,"E_STALL N=%0d cycle=%0d",N,cycle);
            previously_stalled=o_valid && !i_ready;
            previous_data=o_data;
            if (previously_stalled) stalled=stalled+1;
            if (i_valid && o_ready) begin
                if (write_beat==0) begin
                    plan[sent]=driver_id;
                    first_input[sent]=cycle;
                    sent=sent+1;
                end
                for (int lane=0;lane<4;lane++)
                    if (i_data[16*lane+15]) negative=negative+1;
                if (write_beat==NB-1) begin
                    loaded=loaded+1;
                    write_beat=0;
                end else write_beat=write_beat+1;
            end
            if (o_valid && i_ready) begin
                if (result_id>=loaded) $fatal(1,"E_ORDER N=%0d early result",N);
                for (int lane=0;lane<4;lane++) begin
                    index=plan[result_id]*N+4*read_beat+lane;
                    expected = golden[index] ^
                               ((corrupt && result_id==0 && read_beat==0 && lane==0) ? 12'd1 : 12'd0);
                    if (o_data[16*lane +:16] !== {4'b0,expected})
                        $fatal(1,"E_COEFF N=%0d sets=%0d job=%0d vector=%0d coeff=%0d got=%h expected=%h",
                               N,NSETS,result_id,plan[result_id],4*read_beat+lane,o_data[16*lane +:16],expected);
                    checked=checked+1;
                end
                if (read_beat==NB-1) begin
                    dir=plan[result_id] < 12 ? 1 : 0;
                    if (cycle-first_input[result_id]+1 < min_latency[dir])
                        min_latency[dir]=cycle-first_input[result_id]+1;
                    if (cycle-first_input[result_id]+1 > max_latency[dir])
                        max_latency[dir]=cycle-first_input[result_id]+1;
                    result_id=result_id+1;
                    completions=completions+1;
                    if (completions==8) measure_start=cycle;
                    if (completions==128) measure_end=cycle;
                    read_beat=0;
                end else read_beat=read_beat+1;
            end
            if(sent-result_id > peak) peak=sent-result_id;
        end
    end

    task automatic send(input integer id, input integer beats);
        driver_id=id;
        for (int b=0;b<beats;b++) begin
            if (stress && b%19==7) begin
                i_valid=0;
                @(negedge i_clk);
            end
            i_valid=1;
            i_mode_ntt=(b==0 || !stress) ? (id<12) : b[0];
            for(int lane=0;lane<4;lane++) i_data[16*lane+:16]=inputs[id*N+4*b+lane];
            do @(posedge i_clk); while (!o_ready);
            @(negedge i_clk);
        end
    endtask

    task automatic reset();
        i_valid=0; i_rst=1;
        repeat(3) @(negedge i_clk);
        i_rst=0; pause_output=0;
        repeat(3) @(negedge i_clk);
        if(o_valid) $fatal(1,"E_RESET stale output");
    endtask

    initial begin
        cycle=0; completions=0; checked=0; negative=0; stalled=0; peak=0;
        min_latency[0]=2147483647; min_latency[1]=2147483647;
        max_latency[0]=0; max_latency[1]=0;
        stress=$test$plusargs("STRESS");
        single=$test$plusargs("SINGLE");
        corrupt=$test$plusargs("CORRUPT");
        tput=$test$plusargs("TPUT");
        mode=1;
        if ($value$plusargs("MODE=%d", mode)) begin end
        count=single ? 24 : (tput ? 128 : 24);
        $readmemh("vectors_in.mem",inputs);
        $readmemh("vectors_out.mem",golden);
        @(negedge i_clk);
        reset();
        if(stress) begin
            send(3, NB/2);
            reset();
            send(7, NB); i_valid=0;
            repeat(35) @(negedge i_clk);
            reset();
            pause_output=1;
            send(20, NB); i_valid=0;
            while(!o_valid) @(negedge i_clk);
            repeat(9) @(negedge i_clk);
            reset();
            $display("RESET_PASS N=%0d sets=%0d load compute pending_output",N,NSETS);
        end
        for(int job=0;job<count;job++) begin
            send(tput ? (job%12 + (mode==1 ? 0 : 12)) : (job/2+(job%2)*12), NB);
            if(single) begin
                i_valid=0;
                while(completions<job+1) @(negedge i_clk);
            end
        end
        i_valid=0;
        while(completions<count) @(negedge i_clk);
        repeat(10) @(negedge i_clk);
        if(checked!=count*N || negative==0 || (stress && stalled==0)) $fatal(1,"E_COVERAGE");
        if(single) $display("ISOLATED N=%0d sets=%0d NTT=%0d..%0d INTT=%0d..%0d",
                          N,NSETS,min_latency[1],max_latency[1],min_latency[0],max_latency[0]);
        if(tput) $display("TPUT N=%0d sets=%0d mode=%0d batch_cycles=%0d cycles_per_transform=%0.2f",
                         N,NSETS,mode,measure_end-measure_start,real'(measure_end-measure_start)/120.0);
        $display("RELEASE_PASS N=%0d sets=%0d jobs=%0d coefficients=%0d negative_lanes=%0d stalled_beats=%0d peak=%0d",
                 N,NSETS,completions,checked,negative,stalled,peak);
        $finish;
    end
    initial begin
        #200000000;
        $fatal(1,"E_TIMEOUT");
    end
endmodule

