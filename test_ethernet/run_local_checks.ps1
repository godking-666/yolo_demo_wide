$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
Push-Location -LiteralPath $projectRoot
try {
    python -m unittest discover -s test_ethernet -p 'test_*.py' -v
    if ($LASTEXITCODE -ne 0) { throw 'Host tests failed' }
    python test_ethernet/core_test.py
    if ($LASTEXITCODE -ne 0) { throw 'Ethernet packet tests failed' }
    python test_ethernet/e2e_test.py
    if ($LASTEXITCODE -ne 0) { throw 'Combined Ethernet/stream tests failed' }
    & "$PSScriptRoot/run_transport_tests.ps1"
    & "$PSScriptRoot/run_phy_tests.ps1"
    foreach ($testTop in @('tb_eth_byte_fifo','tb_uart_net','tb_uart_active_transition')) {
        $sources = @('source_demo/ethernet/eth_byte_fifo.v','source_demo/uart_mmio.v',
                     'source_demo/uart_rx_fifo.v','source_demo/uart_rx.v','source_demo/uart_tx.v')
        iverilog -g2012 -s $testTop -o "test_ethernet/$testTop.vvp" @sources "test_ethernet/$testTop.sv"
        if ($LASTEXITCODE -ne 0) { throw "$testTop compile failed" }
        vvp "test_ethernet/$testTop.vvp"
        if ($LASTEXITCODE -ne 0) { throw "$testTop simulation failed" }
    }
    python ethernet_work/verify_inputs.py
    if ($LASTEXITCODE -ne 0) { throw 'Input identity audit failed' }
} finally { Pop-Location }
