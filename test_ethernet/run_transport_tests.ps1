$ErrorActionPreference = 'Stop'
$projectDirectory = Split-Path -Parent $PSScriptRoot
$transportSource = Join-Path $projectDirectory 'source_demo/ethernet/eth_stream_transport.v'
$transportTestbench = Join-Path $PSScriptRoot 'tb_eth_stream_transport.v'
$transportExecutable = Join-Path $PSScriptRoot 'transport_tb.vvp'
$transportLog = Join-Path $PSScriptRoot 'transport_test.log'

& iverilog -g2012 -Wall -s tb_eth_stream_transport -o $transportExecutable $transportSource $transportTestbench
if ($LASTEXITCODE -ne 0) { throw 'Icarus transport compilation failed.' }
$transportOutput = & vvp $transportExecutable 2>&1
$transportExit = $LASTEXITCODE
$transportOutput | Set-Content -LiteralPath $transportLog -Encoding UTF8
$transportOutput | Write-Output
if ($transportExit -ne 0) { throw 'Transport simulation failed.' }
if (-not ($transportOutput -match 'PASS eth_stream_transport:')) { throw 'Transport PASS marker missing.' }
