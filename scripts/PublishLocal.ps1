<#
.SYNOPSIS
Builds the JNI library for Windows and SystemCore on this computer and publishes the library to the local Maven repository (~/.m2), where
a robot project with mavenLocal() in its repositories finds it through the vendordep file this prints.

.DESCRIPTION
Needs what WPILib 2027 installs (its JDK), WPILib's SystemCore toolchain, CMake and Visual Studio's C++ build tools with Ninja. WPILib's
installer puts the toolchain under C:\Users\Public\wpilib\2027\toolchain; for one in another place, such as an unpacked archive of
https://github.com/wpilibsuite/opensdk/releases, set GTSAMLOCALIZER_TOOLCHAIN_FILE to its toolchain-config.cmake. It reuses the sources
the Windows build downloaded, so it downloads nothing more. The first SystemCore build compiles GTSAM, which takes a while.
#>
$ErrorActionPreference = 'Stop'
$repository = Split-Path -Parent $PSScriptRoot
$cmake = 'C:\Program Files\CMake\bin\cmake.exe'
$wpilibFolder = 'C:\Users\Public\wpilib\2027'
$bash = 'C:\Program Files\Git\bin\bash.exe'

function Invoke-Checked([string]$description, [scriptblock]$command) {
    Write-Host "== $description"
    & $command
    if ($LASTEXITCODE -ne 0)
        { throw "$description failed (exit $LASTEXITCODE)" }
}

if (-not $env:GTSAMLOCALIZER_TOOLCHAIN_FILE) {
    $toolchain = Get-ChildItem "$wpilibFolder\toolchain\*\systemcore\toolchain-config.cmake" -ErrorAction SilentlyContinue | Select-Object -Last 1
    if ($null -eq $toolchain)
        { throw "No SystemCore toolchain under $wpilibFolder\toolchain; set GTSAMLOCALIZER_TOOLCHAIN_FILE to its toolchain-config.cmake" }
    $env:GTSAMLOCALIZER_TOOLCHAIN_FILE = $toolchain.FullName
}
$systemcoreReadelf = Get-ChildItem "$(Split-Path -Parent $env:GTSAMLOCALIZER_TOOLCHAIN_FILE)\bin\*-readelf.exe" | Select-Object -First 1

Push-Location $repository
try {
    Invoke-Checked 'Configure the Windows build' { & $cmake --preset msvc }
    Invoke-Checked 'Build the Windows JNI library' { & $cmake --build --preset msvc-release --target gtsamlocalizerjni --parallel 8 }
    Invoke-Checked 'Configure the SystemCore build' { & $cmake --preset systemcore-windows }
    Invoke-Checked 'Build the SystemCore JNI library' { & $cmake --build build/systemcore --target gtsamlocalizerjni --parallel 8 }
    Invoke-Checked 'Check the SystemCore JNI library' {
        $env:READELF = $systemcoreReadelf.FullName
        & $bash scripts/check-jni-library.sh build/systemcore/jni/libgtsamlocalizerjni.so jni/src/GTSAMLocalizerJNI.cpp 2.41 3.4.33
    }

    $env:JAVA_HOME = "$wpilibFolder\jdk"
    Push-Location java
    try {
        # This computer builds Windows and SystemCore only; the desktop Linux and macOS libraries come from CI.
        Invoke-Checked 'Publish to the local Maven repository' { & .\gradlew.bat publishToMavenLocal --offline --console=plain -PallowMissingPlatforms }
    } finally {
        Pop-Location
    }
    Write-Host "Published com.levyishai:gtsamlocalizer-java and -jni $((Get-Content version.txt).Trim()) to $env:USERPROFILE\.m2\repository"
    Write-Host "Vendordep file: $repository\java\build\vendordep\GTSAMLocalizer.json"
} finally {
    Pop-Location
}
