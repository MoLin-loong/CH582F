param([string]$ToolchainBin = $env:WCH_TOOLCHAIN_BIN, [switch]$OTA, [switch]$UsbDebug,
    [switch]$MotionHalt, [switch]$MotionStopOnly, [switch]$MotionSleep)

$ErrorActionPreference = 'Stop'
if ((@($MotionHalt, $MotionStopOnly, $MotionSleep) | Where-Object { $_ }).Count -gt 1) {
    throw 'Choose only one motion diagnostic mode.'
}
if (!$ToolchainBin) {
    $onPath = Get-Command riscv-none-embed-gcc.exe -ErrorAction SilentlyContinue
    if ($onPath) {
        $ToolchainBin = Split-Path $onPath.Source
    } else {
        $ToolchainBin = 'D:/DevelopmentTools/WCH/Toolchain/RISC-V Embedded GCC/bin'
    }
}
$gcc = Join-Path $ToolchainBin 'riscv-none-embed-gcc.exe'
$ar = Join-Path $ToolchainBin 'riscv-none-embed-ar.exe'
$objcopy = Join-Path $ToolchainBin 'riscv-none-embed-objcopy.exe'
$size = Join-Path $ToolchainBin 'riscv-none-embed-size.exe'
if (!(Test-Path -LiteralPath $gcc -PathType Leaf)) {
    throw 'WCH GCC 8 was not found. Set WCH_TOOLCHAIN_BIN to its bin directory.'
}

function Invoke-CompilerTool($Program, $Arguments) {
    & $Program @Arguments
    if ($LASTEXITCODE -ne 0) {
        throw "$Program exited with code $LASTEXITCODE."
    }
}

Push-Location $PSScriptRoot
try {
    New-Item -ItemType Directory -Force -Path build,obj | Out-Null
    $arch = @('-march=rv32imac', '-mabi=ilp32')
    $compile = $arch + @('-Os', '-g', '-ffunction-sections', '-fdata-sections',
        '-fno-common', '-msmall-data-limit=8', '-Isdk/SRC/RVMSIS',
        '-Isdk/SRC/StdPeriphDriver/inc', '-Isdk/BLE/HAL/include', '-Isdk/BLE/LIB',
        '-Iapp', '-Imodules/power', '-Imodules/ble_debug', '-Imodules/status_led',
        '-Imodules/board_sensors', '-Imodules/game_protocol', '-Imodules/game_service',
        '-Imodules/imu',
        '-DHAL_SLEEP=FALSE', '-DCENTRAL_MAX_CONNECTION=0',
        '-DBLE_BUFF_MAX_LEN=251', '-DBLE_BUFF_NUM=12', '-DBLE_TX_NUM_EVENT=8')
    if ($OTA) {
        $compile += @('-DWITH_OTA', '-Imodules/ota', '-DBLE_MEMHEAP_SIZE=12288')
    } else {
        $compile += '-DBLE_MEMHEAP_SIZE=10240'
    }
    if ($MotionStopOnly) {
        $UsbDebug = $true
        $compile += '-DWITH_MOTION_STOP_ONLY'
    }
    $modules = @('power', 'ble_debug', 'status_led', 'board_sensors', 'game_protocol', 'game_service')
    if ($UsbDebug) {
        $compile += @('-DWITH_USB_DEBUG', '-Imodules/usb_debug')
        $modules += 'usb_debug'
    }
    if ($MotionHalt) {
        $compile += '-DWITH_MOTION_HALT'
    }
    if ($MotionSleep) {
        $compile += '-DWITH_MOTION_SLEEP'
    }
    $sources = @(Get-ChildItem -LiteralPath sdk/BLE/HAL,sdk/SRC/StdPeriphDriver -Filter '*.c' |
        ForEach-Object { Resolve-Path -Relative -LiteralPath $_.FullName })
    $sources += 'sdk/SRC/Startup/startup_CH583.S', 'sdk/SRC/RVMSIS/core_riscv.c'
    $objects = foreach ($source in $sources) {
        $object = 'build/' + [IO.Path]::GetFileNameWithoutExtension($source) + '.o'
        Invoke-CompilerTool $gcc ($compile + @('-c', $source, '-o', $object))
        $object
    }

    $applicationFlags = $compile + @('-Wall', '-Wextra', '-Werror')
    Invoke-CompilerTool $gcc ($applicationFlags + @('-c', 'app/main.c', '-o', 'build/main.o'))
    $libraries = foreach ($module in $modules) {
        $object = "build/$module.o"
        $archive = "build/lib$module.a"
        Invoke-CompilerTool $gcc ($applicationFlags + @('-c', "modules/$module/$module.c", '-o', $object))
        Invoke-CompilerTool $ar @('rcs', $archive, $object)
        $archive
    }
    $imuObject = 'build/imu.o'
    Invoke-CompilerTool $gcc ($compile + @('-std=gnu++14', '-fno-exceptions', '-fno-rtti',
        '-c', 'modules/imu/imu.cpp', '-o', $imuObject))
    $imuArchive = 'build/libimu.a'
    Invoke-CompilerTool $ar @('rcs', $imuArchive, $imuObject)
    $libraries += $imuArchive

    $link = $arch + @('-nostartfiles', '--specs=nano.specs', '--specs=nosys.specs', '-Wl,--gc-sections')
    $isp = 'sdk/SRC/StdPeriphDriver/libISP583.a'
    $name = 'CH582F_Sleep'
    $linkerScript = 'sdk/SRC/Ld/Link.ld'
    if ($UsbDebug -and !$OTA) {
        $linkerScript = 'build/usb_debug.ld'
        (Get-Content sdk/SRC/Ld/Link.ld -Raw) -replace '__stack_size = 512;', '__stack_size = 1536;' |
            Set-Content -Encoding Ascii $linkerScript
    }
    if ($OTA) {
        $name = 'CH582F_OTA_App'
        $linkerScript = 'build/ota_app.ld'
        $header = Get-Content modules/ota/ota_layout.h -Raw
        $appAddress = [regex]::Match($header, '#define OTA_APP_ADDRESS (0x[0-9a-fA-F]+)').Groups[1].Value
        $appCapacity = [regex]::Match($header, '#define OTA_IMAGE_CAPACITY (0x[0-9a-fA-F]+)').Groups[1].Value
        if (!$appAddress -or !$appCapacity) { throw 'OTA layout could not be read.' }
        $script = (Get-Content sdk/SRC/Ld/Link.ld -Raw) -replace '__stack_size = 512;', '__stack_size = 1536;'
        $flashRegion = 'ORIGIN = 0x00000000, LENGTH = 448K'
        if (!$script.Contains($flashRegion)) { throw 'SDK flash region could not be found.' }
        $script.Replace($flashRegion, "ORIGIN = $appAddress, LENGTH = $appCapacity") |
            Set-Content -Encoding Ascii $linkerScript
        $script.Replace($flashRegion, "ORIGIN = 0x00000000, LENGTH = $appAddress") |
            Set-Content -Encoding Ascii build/ota_boot.ld

        $otaObjects = foreach ($source in 'ota', 'ota_storage', 'ota_crc') {
            Invoke-CompilerTool $gcc ($applicationFlags + @('-c', "modules/ota/$source.c", '-o', "build/$source.o"))
            "build/$source.o"
        }
        Invoke-CompilerTool $ar (@('rcs', 'build/libota.a') + $otaObjects)
        $libraries += 'build/libota.a'
        Invoke-CompilerTool $gcc ($applicationFlags + @('-c', 'boot/entry.S', '-o', 'build/boot_entry.o'))
        Invoke-CompilerTool $gcc ($applicationFlags + @('-D_start=installer_start', '-c',
            'sdk/SRC/Startup/startup_CH583.S', '-o', 'build/installer_startup.o'))
        Invoke-CompilerTool $gcc ($applicationFlags + @('-c', 'boot/installer.c', '-o', 'build/installer.o'))
        Invoke-CompilerTool $gcc ($link + @('-Wl,-Map,build/CH582F_OTA_Boot.map', '-Tbuild/ota_boot.ld',
            '-o', 'build/CH582F_OTA_Boot.elf', 'build/boot_entry.o', 'build/installer_startup.o', 'build/installer.o',
            'build/CH58x_sys.o', 'build/CH58x_clk.o', 'build/CH58x_flash.o',
            'build/ota_storage.o', 'build/ota_crc.o', $isp))
    }

    $elf = "build/$name.elf"
    Invoke-CompilerTool $gcc ($link + @("-Wl,-Map,build/$name.map", "-T$linkerScript",
        '-o', $elf, 'build/main.o') + $objects + @('-Wl,--start-group') + $libraries + @('sdk/BLE/LIB/libCH58xBLE.a',
        $isp, '-lc', '-lgcc', '-lm', '-Wl,--end-group'))
    Invoke-CompilerTool $size @($elf)
    if ($OTA) {
        Invoke-CompilerTool $objcopy @('-O', 'binary', 'build/CH582F_OTA_Boot.elf', 'build/ota_boot.bin')
        Invoke-CompilerTool $objcopy @('-O', 'binary', $elf, 'build/ota_app.bin')
        Invoke-CompilerTool 'python' @('tools/package_ota.py', $appAddress, $appCapacity)
        Write-Host 'Firmware: obj/CH582F_OTA_FirstFlash.bin (.hex also available) and obj/CH582F.ota'
    } else {
        Invoke-CompilerTool $objcopy @('-O', 'ihex', $elf, 'obj/CH582F_Sleep.hex')
        Write-Host 'Firmware: obj/CH582F_Sleep.hex'
    }
} finally {
    Pop-Location
}
