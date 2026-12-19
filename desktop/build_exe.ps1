# 在 desktop 目录下打包单文件 GimbalHMI.exe。
$ErrorActionPreference = "Stop"
Set-Location $PSScriptRoot

python -m pip install -r requirements.txt pyinstaller
python -c "import importlib.metadata as m; v=m.version('ttkbootstrap'); assert v.split('.')[0]=='1', v"
$env:PYTHONPATH = "."
python -m pytest -q
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

$sha = "dev"
try {
    $sha = (git rev-parse --short HEAD).Trim()
    if (-not $sha) { $sha = "dev" }
} catch {
    $sha = "dev"
}
$version = (Get-Date -Format "yyyy.MM.dd") + ".0"
$info = @"
VERSION = "$version"
COMMIT = "$sha"
"@
Set-Content -Path "gimbal_hmi\_build_info.py" -Value $info -Encoding utf8

python -m PyInstaller --noconfirm --clean gimbal_hmi.spec
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

$smoke = Start-Process -FilePath ".\dist\GimbalHMI.exe" -ArgumentList "--smoke-test" -Wait -PassThru -NoNewWindow
if ($smoke.ExitCode -ne 0) {
    if (Test-Path ".\dist\GimbalHMI-smoke.log") { Get-Content ".\dist\GimbalHMI-smoke.log" }
    exit $smoke.ExitCode
}
$esptool = Start-Process -FilePath ".\dist\GimbalHMI.exe" -ArgumentList "--esptool-child","version" -Wait -PassThru -NoNewWindow
if ($esptool.ExitCode -ne 0) { exit $esptool.ExitCode }

Write-Host "已生成 dist\GimbalHMI.exe"
