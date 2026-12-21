param(
    [switch]$IncludeCuda12,
    [switch]$SkipOllama,
    [switch]$SkipModel
)

$ErrorActionPreference = "Stop"

$Desktop = Split-Path -Parent $MyInvocation.MyCommand.Path
$Repo = Split-Path -Parent $Desktop
$Cache = Join-Path $Desktop ".cache"
$Stage = Join-Path $Desktop "stage"
$Release = Join-Path $Desktop "release\win-unpacked"
$Resources = Join-Path $Release "resources"
$VenvPy = Join-Path $Repo ".venv\Scripts\python.exe"
$PyInstaller = Join-Path $Repo ".venv\Scripts\pyinstaller.exe"

New-Item -ItemType Directory -Force -Path $Cache, (Join-Path $Cache "tmp"), (Join-Path $Cache "npm"), (Join-Path $Cache "electron"), (Join-Path $Cache "eb"), (Join-Path $Cache "pyi") | Out-Null

# Keep all heavy caches/temp files on D: (C: has limited free space).
$env:npm_config_cache = Join-Path $Cache "npm"
$env:ELECTRON_CACHE = Join-Path $Cache "electron"
$env:ELECTRON_BUILDER_CACHE = Join-Path $Cache "eb"
$env:PYINSTALLER_CONFIG_DIR = Join-Path $Cache "pyi"
$env:TEMP = Join-Path $Cache "tmp"
$env:TMP = Join-Path $Cache "tmp"

Write-Host "[1/7] Building React UI..." -ForegroundColor Cyan
Push-Location (Join-Path $Repo "gcs\screen\ui")
npm run build
if ($LASTEXITCODE -ne 0) { throw "Vite UI build failed" }
Pop-Location

Write-Host "[2/7] Generating app icons..." -ForegroundColor Cyan
& $VenvPy (Join-Path $Desktop "make_icon.py")
if ($LASTEXITCODE -ne 0) { throw "Icon generation failed" }

Write-Host "[3/7] Installing Electron dependencies..." -ForegroundColor Cyan
Push-Location $Desktop
if (-not (Test-Path (Join-Path $Desktop "node_modules\electron"))) {
    npm install --no-audit --no-fund
    if ($LASTEXITCODE -ne 0) { throw "npm install failed in desktop/" }
}

Write-Host "[4/7] Packaging Electron shell..." -ForegroundColor Cyan
$KeepDir = Join-Path $Stage "keep-resources"
if ($SkipOllama -or $SkipModel) {
    if (Test-Path $KeepDir) { Remove-Item -Recurse -Force $KeepDir }
    New-Item -ItemType Directory -Force -Path $KeepDir | Out-Null
    if ($SkipOllama -and (Test-Path (Join-Path $Resources "ollama"))) {
        Move-Item (Join-Path $Resources "ollama") (Join-Path $KeepDir "ollama")
    }
    if ($SkipModel -and (Test-Path (Join-Path $Resources "ollama-models"))) {
        Move-Item (Join-Path $Resources "ollama-models") (Join-Path $KeepDir "ollama-models")
    }
}
if (Test-Path $Release) { Remove-Item -Recurse -Force $Release }
npx electron-builder --win dir
if ($LASTEXITCODE -ne 0) { throw "electron-builder failed" }
if (Test-Path $KeepDir) {
    New-Item -ItemType Directory -Force -Path $Resources | Out-Null
    foreach ($sub in "ollama","ollama-models") {
        if (Test-Path (Join-Path $KeepDir $sub)) {
            Move-Item (Join-Path $KeepDir $sub) (Join-Path $Resources $sub)
        }
    }
    Remove-Item -Recurse -Force $KeepDir
}
Pop-Location

Write-Host "[5/7] Freezing Python GCS backend with PyInstaller..." -ForegroundColor Cyan
$BackendWork = Join-Path $Stage "pyi-work"
$BackendDist = Join-Path $Stage "pyi-dist"
New-Item -ItemType Directory -Force -Path $BackendWork, $BackendDist, $Resources | Out-Null
& $PyInstaller (Join-Path $Desktop "backend.spec") --noconfirm --workpath $BackendWork --distpath $BackendDist
if ($LASTEXITCODE -ne 0) { throw "PyInstaller backend build failed" }
$TargetBackend = Join-Path $Resources "backend"
if (Test-Path $TargetBackend) { Remove-Item -Recurse -Force $TargetBackend }
Move-Item (Join-Path $BackendDist "RescueSwarmBackend") $TargetBackend

Write-Host "[6/7] Copying config/ into resources..." -ForegroundColor Cyan
$TargetConfig = Join-Path $Resources "config"
if (Test-Path $TargetConfig) { Remove-Item -Recurse -Force $TargetConfig }
Copy-Item -Recurse (Join-Path $Repo "config") $TargetConfig

if (-not $SkipOllama) {
    Write-Host "[7a/7] Bundling Ollama runtime (CUDA 13 + Vulkan + CPU)..." -ForegroundColor Cyan
    $SrcOllama = Join-Path $env:LOCALAPPDATA "Programs\Ollama"
    if (-not (Test-Path (Join-Path $SrcOllama "ollama.exe"))) { throw "Ollama not found at $SrcOllama" }
    $DstOllama = Join-Path $Resources "ollama"
    $DstLib = Join-Path $DstOllama "lib\ollama"
    New-Item -ItemType Directory -Force -Path $DstLib | Out-Null
    Copy-Item -Force (Join-Path $SrcOllama "ollama.exe") $DstOllama
    Copy-Item -Force (Join-Path $SrcOllama "lib\ollama\*") $DstLib -Exclude "cuda_v12","cuda_v13","rocm_v7_1","vulkan"
    Copy-Item -Recurse -Force (Join-Path $SrcOllama "lib\ollama\cuda_v13") (Join-Path $DstLib "cuda_v13")
    Copy-Item -Recurse -Force (Join-Path $SrcOllama "lib\ollama\vulkan") (Join-Path $DstLib "vulkan")
    if ($IncludeCuda12 -and (Test-Path (Join-Path $SrcOllama "lib\ollama\cuda_v12"))) {
        Copy-Item -Recurse -Force (Join-Path $SrcOllama "lib\ollama\cuda_v12") (Join-Path $DstLib "cuda_v12")
    }
}

if (-not $SkipModel) {
    Write-Host "[7b/7] Bundling ONLY qwen3.5:4b manifest + blobs..." -ForegroundColor Cyan
    $SrcModels = Join-Path $env:USERPROFILE ".ollama\models"
    $ManifestRel = "manifests\registry.ollama.ai\library\qwen3.5\4b"
    $SrcManifest = Join-Path $SrcModels $ManifestRel
    if (-not (Test-Path $SrcManifest)) { throw "qwen3.5:4b manifest not found at $SrcManifest" }
    $DstModels = Join-Path $Resources "ollama-models"
    $DstManifest = Join-Path $DstModels $ManifestRel
    $DstBlobs = Join-Path $DstModels "blobs"
    New-Item -ItemType Directory -Force -Path (Split-Path -Parent $DstManifest), $DstBlobs | Out-Null
    Copy-Item -Force $SrcManifest $DstManifest

    $manifest = Get-Content -Raw $SrcManifest | ConvertFrom-Json
    $digests = @($manifest.config.digest) + @($manifest.layers | ForEach-Object { $_.digest })
    foreach ($digest in ($digests | Select-Object -Unique)) {
        $blobName = $digest.Replace(":", "-")
        $srcBlob = Join-Path $SrcModels "blobs\$blobName"
        if (-not (Test-Path $srcBlob)) { throw "Missing model blob $srcBlob" }
        Write-Host "  copying $blobName"
        Copy-Item -Force $srcBlob (Join-Path $DstBlobs $blobName)
    }
}

$totalGB = [math]::Round(((Get-ChildItem $Release -Recurse -File | Measure-Object Length -Sum).Sum) / 1GB, 2)
Write-Host ""
Write-Host "DONE: $Release\RescueSwarm GCS.exe ($totalGB GB total)" -ForegroundColor Green
