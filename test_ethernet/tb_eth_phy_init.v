`timescale 1ns/1ps
module tb_eth_phy_init;
    reg clk=0;
    always #4 clk=~clk;
    reg restart=0;
    wire phy_rstn,mdc,ready,link_up,fault;
    tri1 mdio;
    // Short waits stress model reset cancellation; production is 10/200ms.
    eth_phy_init #(.RESET_CYCLES(5),.SETTLE_CYCLES(7),
                   .POLL_CYCLES(40),.MDC_HALF_CYCLES(63)) dut
        (.clk(clk),.restart(restart),.phy_rstn(phy_rstn),.mdc(mdc),.mdio(mdio),
         .ready(ready),.link_up(link_up),.fault(fault));

    reg responding=1, corrupt_tx=0;
    reg [4:0] slave_address=3;
    reg [15:0] status=16'h002c;
    // Independent standard-field decoder. Only MDC/MDIO pins determine the
    // PHY response, never the master's bit_index/frame/state.
    localparam PRE=0,ST1=1,OP=2,PHYAD=3,REGAD=4,RTA=5,RDATA=6,RIDLE=7,
               WTA1=8,WTA0=9,WDATA=10;
    integer model_state=PRE, preamble_ones=0, field_left=0, phy_t6_ns=0;
    reg [1:0] opcode=0;
    reg [4:0] decoded_phy=0,regnum=0;
    reg selected=0,slave_drive=0,slave_data=1;
    reg [15:0] page=0,txcr=16'ha055,rxcr=16'h5a50,powercr=16'h1236;
    reg [15:0] anar=16'h01e1,gbcr=16'h0300,bmcr=0,mmd_ctrl=0,mmd_addr=0,eee=6;
    reg [15:0] read_data=0;
    reg [15:0] incoming=0;
    integer transactions=0;
    integer reset_generation=0, canceled_drives=0;
    reg drive_request=0, request_valid=0, requested_oe=0, requested_data=1;
    integer requested_generation=0;
    reg drive_worker_busy=0;
    assign mdio=(slave_drive && responding) ? slave_data : 1'bz;

    initial begin
        if (!$value$plusargs("T6=%d",phy_t6_ns)) phy_t6_ns=0;
        if (phy_t6_ns<0 || phy_t6_ns>300) $fatal(1,"t6 must be in RTL8211F range0..300ns");
        $display("PHY_REFERENCE_MODEL posedge+t6=%0dns; reset epoch cancels stale output",phy_t6_ns);
    end

    // Only one output can be pending: the1008ns MDC period exceeds t6<=300ns.
    // A generation token is necessary: our short PHY reset can be released
    // before an old300ns response expires. Testing only phy_rstn is insufficient.
    task request_drive(input next_oe,input next_data);
        begin
            if (drive_worker_busy) $fatal(1,"Reference PHY output events overlap");
            requested_oe=next_oe;requested_data=next_data;
            requested_generation=reset_generation;request_valid=1;
            drive_request=~drive_request;
        end
    endtask
    always @(drive_request) begin : delayed_phy_output
        integer saved_generation;
        reg saved_oe,saved_data;
        if (request_valid) begin
            drive_worker_busy=1;
            saved_generation=requested_generation;
            saved_oe=requested_oe;saved_data=requested_data;
            #(phy_t6_ns);
            if (phy_rstn && saved_generation==reset_generation) begin
                slave_drive=saved_oe;slave_data=saved_data;
            end else canceled_drives=canceled_drives+1;
            drive_worker_busy=0;
        end
    end

    function [15:0] read_register(input [4:0] number);
        begin
            read_register=16'hffff;
            if (number==2) read_register=16'h001c;
            else if (number==3) read_register=16'hc916;
            else if (number==31) read_register=page;
            else if (page==16'h0d08 && number==17) read_register=corrupt_tx ? (txcr & 16'hfeff) : txcr;
            else if (page==16'h0d08 && number==21) read_register=rxcr;
            else if (page==16'h0a43 && number==24) read_register=powercr;
            else if (page==16'h0a43 && number==26) read_register=status;
            else if (page==0 && number==4) read_register=anar;
            else if (page==0 && number==9) read_register=gbcr;
            else if (page==0 && number==0) read_register=bmcr & 16'hfdff;
            else if (page==0 && number==14 && mmd_ctrl==16'h4007 && mmd_addr==16'h003c)
                read_register=eee;
        end
    endfunction
    task write_register(input [4:0] number,input [15:0] data);
        begin
            if (number==31) page=data;
            else if (page==16'h0d08 && number==17) txcr=data;
            else if (page==16'h0d08 && number==21) rxcr=data;
            else if (page==16'h0a43 && number==24) powercr=data;
            else if (page==0 && number==4) anar=data;
            else if (page==0 && number==9) gbcr=data;
            else if (page==0 && number==0) bmcr=data;
            else if (page==0 && number==13) mmd_ctrl=data;
            else if (page==0 && number==14 && mmd_ctrl==16'h0007) mmd_addr=data;
            else if (page==0 && number==14 && mmd_ctrl==16'h4007 && mmd_addr==16'h003c)
                eee=data;
            else $fatal(1,"unexpected MDIO write page=%h reg=%d",page,number);
        end
    endtask

    always @(negedge phy_rstn) begin
        reset_generation=reset_generation+1;
        model_state=PRE;preamble_ones=0;field_left=0;
        opcode=0;decoded_phy=0;regnum=0;selected=0;
        slave_drive=0;slave_data=1;read_data=0;incoming=0;page=0;
        txcr=16'ha055; rxcr=16'h5a50; powercr=16'h1236;
        anar=16'h01e1; gbcr=16'h0300; bmcr=0; mmd_ctrl=0; mmd_addr=0; eee=6;
    end
    always @(posedge mdc) begin
        if (!phy_rstn) $fatal(1,"MDC active during PHY reset");
        case(model_state)
            PRE: begin
                if(mdio===1'b1) preamble_ones=preamble_ones+1;
                else if(mdio===1'b0 && preamble_ones>=32) begin model_state=ST1;preamble_ones=0;end
                else $fatal(1,"missing preamble or unknown MDIO input");
            end
            ST1: begin
                if(mdio!==1'b1) $fatal(1,"bad Clause22 start");
                model_state=OP;field_left=2;opcode=0;
            end
            OP: begin
                opcode={opcode[0],mdio};field_left=field_left-1;
                if(field_left==0) begin model_state=PHYAD;field_left=5;decoded_phy=0;end
            end
            PHYAD: begin
                decoded_phy={decoded_phy[3:0],mdio};field_left=field_left-1;
                if(field_left==0) begin model_state=REGAD;field_left=5;regnum=0;end
            end
            REGAD: begin
                regnum={regnum[3:0],mdio};field_left=field_left-1;
                if(field_left==0) begin
                    selected=(decoded_phy==slave_address) && responding;
                    read_data=selected ? read_register(regnum) : 16'hffff;
                    if(opcode==2'b10) model_state=RTA;
                    else if(opcode==2'b01) model_state=WTA1;
                    else $fatal(1,"bad Clause22 opcode=%b",opcode);
                end
            end
            // Fig6: first rising edge after REGAD sees Z, then PHY produces TA0.
            RTA: begin request_drive(selected,0);model_state=RDATA;field_left=15;end
            RDATA: begin
                request_drive(selected,read_data[field_left]);
                if(field_left==0) model_state=RIDLE;else field_left=field_left-1;
            end
            RIDLE: begin request_drive(0,1);transactions=transactions+1;model_state=PRE;preamble_ones=0;end
            WTA1: begin
                if(mdio!==1'b1) $fatal(1,"bad write TA1");
                model_state=WTA0;
            end
            WTA0: begin
                if(mdio!==1'b0) $fatal(1,"bad write TA0");
                model_state=WDATA;field_left=16;incoming=0;
            end
            WDATA: begin
                incoming={incoming[14:0],mdio};field_left=field_left-1;
                if(field_left==0) begin
                    if(selected) write_register(regnum,incoming);
                    transactions=transactions+1;model_state=PRE;preamble_ones=0;
                end
            end
            default: $fatal(1,"Invalid reference PHY state");
        endcase
    end

    task reset_phy;
        begin
            @(negedge clk); restart=1;
            repeat(3) @(negedge clk);
            restart=0;
        end
    endtask
    integer cancellation_before=0;
    initial begin
        wait(ready); wait(link_up); #10;
        if (fault || dut.phy_addr!=3 || txcr!=16'ha155 || rxcr!=16'h5a58 ||
            powercr!=(16'h1236 & 16'heff9) || anar!=1 || gbcr!=16'h0200 || eee!=0)
            $fatal(1,"configuration/read-modify-write mismatch");
        $display("PASS PHY address scan, RGMII-ID readback, gigabit-only advertisement, EEE off");
        status=16'h001c; wait(!link_up);
        if (!ready || fault) $fatal(1,"100Mbps status must inhibit MAC without config fault");
        status=16'h002c; wait(link_up);
        status=16'h000c; wait(!link_up);
        if (!ready || fault) $fatal(1,"10Mbps status must inhibit MAC without config fault");
        status=16'h002c; wait(link_up);
        status=16'h0024; wait(!link_up);
        if (!ready || fault) $fatal(1,"half-duplex gigabit must inhibit MAC");
        status=16'h002c; wait(link_up);
        status=0; wait(!link_up);
        status=16'h002c; wait(link_up);
        $display("PASS speed/duplex/link qualification and unplug/replug polling");
        // Reset after a selected read response has been scheduled. With t6=300
        // reset is already released before that response expires: epoch guard
        // must still cancel it, and the next address scan must start cleanly.
        wait(model_state==RTA && selected);
        @(posedge mdc);#1;
        cancellation_before=canceled_drives;
        reset_phy();wait(phy_rstn);#(phy_t6_ns+16);
        if(slave_drive!==0) $fatal(1,"stale PHY response drove MDIO after short reset");
        if(phy_t6_ns>0 && canceled_drives<=cancellation_before)
            $fatal(1,"delayed response was not canceled across reset");
        wait(link_up);
        if(fault) $fatal(1,"mid-read reset did not recover");
        $display("PASS mid-read short reset cancels pending output (canceled=%0d)",canceled_drives);
        responding=0; wait(fault);
        if (ready || link_up) $fatal(1,"missing TA did not fail closed");
        responding=1; reset_phy(); wait(link_up);
        if (fault) $fatal(1,"restart failed to recover");
        $display("PASS missing-TA fault and explicit restart recovery");
        corrupt_tx=1; reset_phy(); wait(fault);
        if (ready || link_up) $fatal(1,"bad delay readback enabled MAC");
        $display("PASS delay readback mismatch inhibits ready");
        corrupt_tx=0; slave_address=0; reset_phy(); wait(link_up);
        if (dut.phy_addr!=0 || fault) $fatal(1,"strap000 fallback failed");
        $display("PASS address0 single-PHY fallback after scanning addresses1..7");
        responding=0; reset_phy(); wait(fault);
        if (dut.phy_addr!=0 || ready) $fatal(1,"scan exhaustion failure");
        $display("PASS no-PHY scan exhaustion, transactions=%0d",transactions);
        $display("PHY_TEST_PASS t6=%0d transactions=%0d canceled_drives=%0d",phy_t6_ns,transactions,canceled_drives); $finish;
    end
    initial begin #20000000; $fatal(1,"PHY test timeout state=%0d step=%0d",dut.state,dut.step); end
endmodule
