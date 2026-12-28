# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

<#
.SYNOPSIS
Builds the JNI library for Windows and the RoboRIO on this computer and publishes the library to the local Maven repository (~/.m2), where
a robot project with mavenLocal() in its repositories finds it through the vendordep file this prints.

.DESCRIPTION
Needs what WPILib 2026 installs (its JDK and its RoboRIO toolchain), CMake and Visual Studio's C++ build tools with Ninja. It reuses the
sources the Windows build downloaded, so it downloads nothing more. The first RoboRIO build compiles GTSAM, which takes a while.
#>
$ErrorActionPreference = 'Stop'
$repository = Split-Path -Parent $PSScriptRoot
$cmake = 'C:\Program Files\CMake\bin\cmake.exe'
$wpilibJdk = 'C:\Users\Public\wpilib\2026\jdk'
$roborioReadelf = 'C:\Users\Public\wpilib\2026\roborio\bin\arm-frc2025-linux-gnueabi-readelf.exe'
$bash = 'C:\Program Files\Git\bin\bash.exe'

function Invoke-Checked([string]$description, [scriptblock]$command) {
    Write-Host "== $description"
    & $command
    if ($LASTEXITCODE -ne 0)
        { throw "$description failed (exit $LASTEXITCODE)" }
}

Push-Location $repository
try {
    Invoke-Checked 'Configure the Windows build' { & $cmake --preset msvc }
    Invoke-Checked 'Build the Windows JNI library' { & $cmake --build --preset msvc-release --target gtsamlocalizerjni --parallel 8 }
    Invoke-Checked 'Configure the RoboRIO build' { & $cmake --preset roborio-windows }
    Invoke-Checked 'Build the RoboRIO JNI library' { & $cmake --build build/roborio --target gtsamlocalizerjni --parallel 8 }
    Invoke-Checked 'Check the RoboRIO JNI library' {
        $env:READELF = $roborioReadelf
        & $bash scripts/check-jni-library.sh build/roborio/jni/libgtsamlocalizerjni.so jni/src/GTSAMLocalizerJNI.cpp 2.24 3.4.30
    }

    $env:JAVA_HOME = $wpilibJdk
    Push-Location java
    try {
        # This computer builds Windows and the RoboRIO only; the desktop Linux and macOS libraries come from CI.
        Invoke-Checked 'Publish to the local Maven repository' { & .\gradlew.bat publishToMavenLocal --offline --console=plain -PallowMissingPlatforms }
    } finally {
        Pop-Location
    }
    Write-Host "Published com.levyishai:gtsamlocalizer-java and -jni $((Get-Content version.txt).Trim()) to $env:USERPROFILE\.m2\repository"
    Write-Host "Vendordep file: $repository\java\build\vendordep\GTSAMLocalizer.json"
} finally {
    Pop-Location
}
