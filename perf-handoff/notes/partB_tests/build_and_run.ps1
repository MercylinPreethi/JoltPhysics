param([string]$Wt, [string]$Name, [string]$Extra = '')
$sp = '<scratch folder holding epa_equiv_test.cpp and the scratch_jbrB_old copies of the master headers>'
$exe = "$sp\scratch_jbrB_equiv_$Name.exe"
$args2 = @('/nologo','/O2','/arch:AVX2','/EHsc','/std:c++17',"/I$Wt","/I$sp\scratch_jbrB_old",'/DJPH_DEBUG_RENDERER','/DJPH_OBJECT_STREAM')
if ($Extra) { $args2 += $Extra.Split(' ') }
$args2 += @("$sp\scratch_jbrB_equiv.cpp", "/Fo$sp\scratch_jbrB_equiv_$Name.obj", "/Fe$exe")
Write-Output ("CMD: C:\LLVM-23.1.5\bin\clang-cl.exe " + ($args2 -join ' '))
& C:\LLVM-23.1.5\bin\clang-cl.exe @args2
Write-Output "BUILD EXIT: $LASTEXITCODE"
if ($LASTEXITCODE -eq 0) { & $exe; Write-Output "RUN EXIT: $LASTEXITCODE" }
