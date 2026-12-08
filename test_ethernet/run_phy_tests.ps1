param(
    [string]$PdsSimLib = 'E:\pds\pango\PDS_2025.2-ads\arch\vendor\pango\verilog\simulation',
    [ValidateSet('All','Init','Rgmii')][string]$Scope = 'All'
)
$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
$logStem = if ($Scope -eq 'Init') { 'phy_init_test' } elseif ($Scope -eq 'Rgmii') { 'phy_rgmii_test' } else { 'phy_test' }
$logPath = Join-Path $PSScriptRoot ($logStem + '.log')
$resultPath = Join-Path $PSScriptRoot ($logStem + '_results.json')
$results = @()
$caseResults = @()
$sourceIdentity = @()
$allPassed = $false
$started = (Get-Date).ToString('o')
$testCases = @(
    @{Name='phy_init'; Top='tb_eth_phy_init'; Source='eth_phy_init.v'; Marker='PHY_TEST_PASS'; Vendor=$false; Scope='Init'},
    @{Name='phy_rgmii'; Top='tb_eth_phy_rgmii'; Source='eth_rgmii_io.v'; Marker='PHY_RGMII_TEST_PASS'; Vendor=$true; Scope='Rgmii'}
)
$selectedCases = @($testCases | Where-Object { $Scope -eq 'All' -or $_.Scope -eq $Scope })
Push-Location -LiteralPath $projectRoot
try {
    foreach ($testCase in $selectedCases) {
        foreach ($sourcePath in @("test_ethernet/$($testCase.Top).v", "source_demo/ethernet/$($testCase.Source)")) {
            $sourceIdentity += [ordered]@{Path=$sourcePath; SHA256=(Get-FileHash -LiteralPath $sourcePath -Algorithm SHA256).Hash.ToLowerInvariant()}
        }
        $buildArgs = @('-g2012','-Wall','-s',$testCase.Top,'-o',"test_ethernet/$($testCase.Name).vvp")
        if ($testCase.Vendor) { $buildArgs += @('-y',$PdsSimLib) }
        $buildArgs += @("test_ethernet/$($testCase.Top).v","source_demo/ethernet/$($testCase.Source)")
        $buildOutput = @(& iverilog.exe @buildArgs 2>&1)
        $buildExit = $LASTEXITCODE
        $results += $buildOutput
        if ($buildExit -ne 0) { throw "$($testCase.Name) compile failed: $buildOutput" }
        $delays = if ($testCase.Name -eq 'phy_init') { @(0,300) } else { @(-1) }
        foreach ($delay in $delays) {
            $runArgs = @("test_ethernet/$($testCase.Name).vvp")
            $marker = $testCase.Marker
            if ($delay -ge 0) { $runArgs += "+T6=$delay"; $marker += " t6=$delay " }
            $results += "RUN $($testCase.Name) t6_ns=$delay"
            $runOutput = @(& vvp.exe @runArgs 2>&1)
            $runExit = $LASTEXITCODE
            $results += $runOutput
            $runText = $runOutput -join "`n"
            # Some Windows vvp builds return0 even for $fatal; require both
            # the correct case marker and absence of FATAL/ERROR text.
            $passed = $runExit -eq 0 -and $runText -notmatch 'FATAL|ERROR' -and $runText -match [regex]::Escape($marker)
            $caseResults += [ordered]@{Name=$testCase.Name; T6Ns=$delay; ExitCode=$runExit; Passed=$passed; Output=$runText}
            $runOutput | Write-Output
            if (-not $passed) { throw "$($testCase.Name) t6=$delay simulation failed: $runText" }
        }
    }
    $allPassed = $true
} finally {
    $sourcesUnchanged = $true
    foreach ($entry in $sourceIdentity) {
        if ((Get-FileHash -LiteralPath $entry.Path -Algorithm SHA256).Hash.ToLowerInvariant() -ne $entry.SHA256) { $sourcesUnchanged=$false }
    }
    $results | Set-Content -LiteralPath $logPath -Encoding utf8
    [ordered]@{Scope=$Scope; Started=$started; Finished=(Get-Date).ToString('o');
        Passed=($allPassed -and $sourcesUnchanged); SourcesUnchanged=$sourcesUnchanged;
        SourceHashes=$sourceIdentity; Cases=$caseResults} |
        ConvertTo-Json -Depth 6 | Set-Content -LiteralPath $resultPath -Encoding utf8
    Pop-Location
}
if (-not $sourcesUnchanged) { throw 'Test input changed during the PHY regression' }
