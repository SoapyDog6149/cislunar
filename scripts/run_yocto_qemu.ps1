param(
    [string]$DeployDir = "$PSScriptRoot\..\build\yocto\build-qemuarm64\tmp\deploy\images\qemuarm64",
    [int]$VbusPort = 9200
)

$ErrorActionPreference = "Stop"
$Kernel = Join-Path $DeployDir "Image"
$RootFs = Join-Path $DeployDir "cislunar-fsw-image-qemuarm64.ext4"

if (-not (Get-Command qemu-system-aarch64 -ErrorAction SilentlyContinue)) {
    Write-Error "qemu-system-aarch64 not found on PATH. Install QEMU for Windows first."
}
if (-not (Test-Path $Kernel) -or -not (Test-Path $RootFs)) {
    Write-Error "Yocto artifacts missing under $DeployDir. Run scripts/build_yocto_image.sh first."
}

Write-Host "[qemu] booting Yocto ARM64 flight computer -> VBUS TCP 127.0.0.1:$VbusPort"
Write-Host "[qemu] launch Cislunar with: `$env:CISLUNAR_YOCTO_ADDR='127.0.0.1:$VbusPort'; .\target\release\ui.exe"

& qemu-system-aarch64 `
    -machine virt -cpu cortex-a57 -smp 2 -m 256M `
    -nographic `
    -kernel $Kernel `
    -drive "file=$RootFs,if=virtio,format=raw" `
    -append "root=/dev/vda rw console=ttyAMA0 quiet" `
    -device virtio-serial-pci `
    -chardev "socket,id=vbus0,host=127.0.0.1,port=$VbusPort,server=on,wait=off" `
    -device "virtserialport,chardev=vbus0,name=vport0p1"
