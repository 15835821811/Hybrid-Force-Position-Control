# Run only the requested Python entry point; no global environment changes.
# Override these two variables for a separately provisioned matching environment.
$ErrorActionPreference = 'Stop'
$python = $env:S03R0_PYTHON
# ASCII source also works when Windows PowerShell 5 reads UTF-8 without a BOM.
if (-not $python) { $python = 'E:\diffusion_' + [char]0x7ea0 + [char]0x6b63 + '\tmp\ffgd-python\cpython-3.10.19-windows-x86_64-none\python.exe' }
$packages = $env:S03R0_SITEPACKAGES
if (-not $packages) {
    $projectName = -join ([char[]](0x529b,0x4f4d,0x5f62,0x6df7,0x5408,0x63a7,0x5236))
    $packages = 'C:\Users\admin\.codex\worktrees\n200-postgrasp-baseline\' + $projectName + '\.venv310\Lib\site-packages'
}
if (-not (Test-Path -LiteralPath $python)) { throw 'Set S03R0_PYTHON to a Python 3.10.19 executable.' }
if (-not (Test-Path -LiteralPath $packages)) { throw 'Set S03R0_SITEPACKAGES to the matching scientific package directory.' }
$env:PYTHONPATH = $packages
$env:PYTHONDONTWRITEBYTECODE = '1'
$env:PYTHONIOENCODING = 'utf-8'
$env:OPENBLAS_NUM_THREADS = '1'
$env:OMP_NUM_THREADS = '1'
$env:MPLBACKEND = 'Agg'
& $python @args
exit $LASTEXITCODE
