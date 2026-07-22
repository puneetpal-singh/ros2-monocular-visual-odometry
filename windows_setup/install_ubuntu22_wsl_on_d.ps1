param(
    [string]$DistroName = "Ubuntu-22.04-D",
    [string]$InstallPath = "D:\WSL\Ubuntu-22.04",
    [string]$DownloadPath = "D:\WSL\downloads\ubuntu-jammy-wsl-amd64-wsl.rootfs.tar.gz"
)

$ErrorActionPreference = "Stop"

$RootfsUrl = "https://cloud-images.ubuntu.com/wsl/releases/22.04/current/ubuntu-jammy-wsl-amd64-wsl.rootfs.tar.gz"

Write-Host "This keeps the Ubuntu filesystem on: $InstallPath"
Write-Host "The Windows WSL feature itself is still a Windows component and may use a small amount of C:."

New-Item -ItemType Directory -Force -Path (Split-Path -Parent $DownloadPath) | Out-Null
New-Item -ItemType Directory -Force -Path $InstallPath | Out-Null

if (-not (Test-Path -LiteralPath $DownloadPath)) {
    Write-Host "Downloading Ubuntu 22.04 WSL rootfs to $DownloadPath"
    Invoke-WebRequest -Uri $RootfsUrl -OutFile $DownloadPath
} else {
    Write-Host "Using existing rootfs: $DownloadPath"
}

Write-Host "Importing $DistroName into $InstallPath"
wsl --import $DistroName $InstallPath $DownloadPath --version 2
wsl --set-default $DistroName

Write-Host ""
Write-Host "Imported. Start it with:"
Write-Host "  wsl -d $DistroName"
Write-Host ""
Write-Host "Inside Ubuntu, run:"
Write-Host "  bash /mnt/d/M/New_Project/monocular_vo/windows_setup/setup_ros2_humble_and_test.sh"
