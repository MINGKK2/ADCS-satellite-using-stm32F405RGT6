param(
  [string]$Compiler='C:\msys64\ucrt64\bin\gcc.exe',
  [string]$Python='python'
)
$ErrorActionPreference='Stop'
$root=Split-Path -Parent $PSScriptRoot
$firmware=Join-Path $root 'firmware'
$tests=Join-Path $root 'tests'
if(!(Test-Path -LiteralPath $Compiler)) { $Compiler=(Get-Command gcc -ErrorAction Stop).Source }
$sun=Join-Path $env:TEMP ('adcs-sun-'+[guid]::NewGuid().ToString('N')+'.exe')
$cal=Join-Path $env:TEMP ('adcs-cal-'+[guid]::NewGuid().ToString('N')+'.exe')
function Run-Checked([string]$exe,[string[]]$arguments) {
  & $exe @arguments
  if($LASTEXITCODE -ne 0) { throw "$exe exited with code $LASTEXITCODE" }
}
try {
  $common=@('-std=c11','-O2','-Wall','-Wextra','-Werror',"-I$firmware\Core\Inc")
  Run-Checked $Compiler ($common+@((Join-Path $tests 'test-sun-tracker.c'),'-o',$sun))
  Run-Checked $sun @()
  Run-Checked $Compiler (@('-DCALIBRATION_STORE_HOST_TEST',"-I$tests\flash-stub")+$common+@((Join-Path $tests 'test-calibration-rollback.c'),(Join-Path $firmware 'Core\Src\calibration_store.c'),'-o',$cal))
  Run-Checked $cal @()
  $elf=Join-Path $firmware 'Debug\STM32CubeIDE.elf'
  if(Test-Path -LiteralPath $elf) {
    Run-Checked $Python @((Join-Path $PSScriptRoot 'check-calibration-elf.py'),$elf)
  } else {
    Write-Output 'ELF check skipped: build Debug first.'
  }
  Write-Output 'FIRMWARE_HOST_TESTS_OK'
} finally {
  foreach($file in @($sun,$cal)) {
    if(Test-Path -LiteralPath $file) { Remove-Item -LiteralPath $file -Force }
  }
}
