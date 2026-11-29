# Boot one QNX 8.0 guest on Windows with software emulation

On Windows 11 x64 with firmware virtualization disabled, a single QNX SDP 8.0 VirtualBox-format image booted under portable QEMU 11.1.0 using TCG. The installed `com.qnx.qnx800.host.mkqnximage` package was `0.6.0.06031T202610011839L`. The guest reported QNX 8.0.0 on x86-64 and answered SSH with its generated host key verified. QNX documents Windows with VirtualBox or VMware and Ubuntu with QEMU. The Windows TCG route below is a tested project fallback. Its timing measurements describe an emulated guest on that host. [QNX image generator and support matrix](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/m/mkqnximage.html) · [QEMU software emulation](https://www.qemu.org/docs/master/about/emulation.html)

## Generate the base disk and dedicated keys

Use your own licensed Windows SDP installation with the x86-64 target, VirtualBox's `VBoxManage` for the image postbuild, and Windows OpenSSH. Keep the workspace below in your own private local application-data directory. The SDP, image, private keys and SSH configuration belong there. The public project contains source code and build instructions. Generate a separate key for this disposable development guest. The example uses a passphrase-free key held in your user profile. To protect the key with a passphrase, omit `-N ""` and load it into your SSH agent for unattended runs.

In **Command Prompt**, use a new guest folder for the initial build. Set `SDP_ROOT` to the installation path shown in QNX Software Center.

```bat
set "GUEST_DIR=%LOCALAPPDATA%\ThresholdBench\guest"
set "SDP_ROOT=%USERPROFILE%\qnx800"
mkdir "%GUEST_DIR%\image"
mkdir "%GUEST_DIR%\keys"
ssh-keygen -q -t ed25519 -N "" -f "%GUEST_DIR%\keys\controller"
call "%SDP_ROOT%\qnxsdp-env.bat"
cd /d "%GUEST_DIR%\image"
call mkqnximage --type=vbox --arch=x86_64 --boot-mode=default --cpu=1 --hostname=guide-bench --ssh-ident=../keys/controller.pub --sshd-pregen=yes
```

`--boot-mode=default` selects BIOS for this image. The tested generator writes `output/disk-vbox.vmdk`, a descriptor, and `output/disk-vbox`, its complete flat disk extent. The guest uses `devb-eide`, a VGA console and the `vtnet_pci` network driver. `image/local/ssh-ident` contains the generated public host keys for pinning. `keys/controller` is your private client key. The generator installs `keys/controller.pub` into the guest development root account. The validation run supplied the equivalent absolute `/cygdrive/c/.../keys/controller.pub` path. Choose a fresh guest name if `guide-bench` already exists.

## Run QEMU with a persistent overlay

Point `QEMU_DIR` at your installed or unpacked Windows QEMU directory, including its `share` firmware files. The verified build used a portable extraction of a hash-checked vendor installer. In **PowerShell**, use these commands for the initial start and subsequent starts. Keep the base file in place while the overlay exists. Allow only one running instance to use this overlay.

```powershell
$guestDir = Join-Path $env:LOCALAPPDATA 'ThresholdBench/guest'
$emulator = Join-Path $env:QEMU_DIR 'qemu-system-x86_64.exe'
$imageTool = Join-Path $env:QEMU_DIR 'qemu-img.exe'
$baseDisk = Join-Path $guestDir 'image/output/disk-vbox'
$overlay = Join-Path $guestDir 'session.qcow2'
if (!(Test-Path -LiteralPath $overlay)) {
    & $imageTool create -f qcow2 -F raw -b $baseDisk $overlay
    if ($LASTEXITCODE -ne 0) { throw 'Overlay creation failed' }
}
$qemuArgs = @(
    '-machine','pc','-accel','tcg,thread=single','-cpu','max','-smp','1','-m','1024',
    '-rtc','base=utc','-boot','c','-vga','std','-display','none','-serial','none',
    '-drive','file=session.qcow2,format=qcow2,if=ide,index=0',
    '-netdev','user,id=net0,hostfwd=tcp:127.0.0.1:2222-:22',
    '-device','virtio-net-pci,netdev=net0','-monitor','none','-no-reboot'
)
$vm = Start-Process -FilePath $emulator -ArgumentList $qemuArgs -WorkingDirectory $guestDir `
    -WindowStyle Hidden -PassThru -RedirectStandardError (Join-Path $guestDir 'qemu-err.log')
$vm.Id
```

The overlay stores only changes to the base disk, including uploaded programs. The guest obtains a DHCP address from QEMU user-mode networking. SSH connects to port 2222 on loopback. The BIOS image writes its boot console to VGA. If boot diagnostics are needed, replace `-display none` with a visible VGA display for that launch, or add a private loopback QMP monitor and use `screendump`. [QEMU drives, forwarding and displays](https://www.qemu.org/docs/master/system/invocation.html)

## Pin the host key and verify SSH

From the same PowerShell session create a configuration for this guest only. The native Windows OpenSSH client and this guest interoperated with AES-128-CTR and HMAC-SHA-256. In the tested environment the automatically negotiated MAC produced an integrity error. The explicit settings below retain server identity verification.

```powershell
$sshConfig = Join-Path $guestDir 'ssh_config'
$identity = (Join-Path $guestDir 'keys/controller').Replace('\','/')
$known = (Join-Path $guestDir 'image/local/ssh-ident').Replace('\','/')
@(
    'Host guide-bench-local','    HostName 127.0.0.1','    Port 2222','    User root',
    '    BatchMode yes','    IdentitiesOnly yes',('    IdentityFile "' + $identity + '"'),
    ('    UserKnownHostsFile "' + $known + '"'),'    StrictHostKeyChecking yes',
    '    Ciphers aes128-ctr','    MACs hmac-sha2-256','    ConnectTimeout 8'
) | Set-Content -Encoding ascii -LiteralPath $sshConfig
ssh -F $sshConfig guide-bench-local 'uname -a && id && pidin info'
```

Run the SSH check after the guest's SSH service starts. `scp -F $sshConfig SOURCE guide-bench-local:DESTINATION` uses the same verified connection. Successful target evidence includes `uname -a`, compiler invocation, actual program output and exit status.

For an orderly stop, run `ssh -F $sshConfig guide-bench-local 'sync && shutdown -S reboot'`. QEMU's `-no-reboot` causes the emulator to exit when QNX requests the reboot. Wait for the recorded QEMU process to exit before launching the same arguments and overlay again. To rotate the keys, build a new separate private guest directory and regenerate its pins and overlay together. [QNX shutdown](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/s/shutdown.html)
