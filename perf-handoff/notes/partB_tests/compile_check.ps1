param([string]$Branch, [string[]]$Tus)
$sp = '<scratch folder holding epa_equiv_test.cpp and the scratch_jbrB_old copies of the master headers>'
$wt = "<worktrees folder>\$Branch"
$out = Join-Path $sp "scratch_jbrB_obj_$Branch"
New-Item -ItemType Directory -Force $out | Out-Null
foreach ($tu in $Tus) {
	$name = [IO.Path]::GetFileNameWithoutExtension($tu)
	$cmd = "C:\LLVM-23.1.5\bin\clang-cl.exe /nologo /O2 /arch:AVX2 /c /EHsc /std:c++17 /I$wt /DJPH_DEBUG_RENDERER /DJPH_OBJECT_STREAM /DJPH_PROFILE_ENABLED $wt\$tu /Fo$out\$name.obj"
	Write-Output "CMD: $cmd"
	& C:\LLVM-23.1.5\bin\clang-cl.exe /nologo /O2 /arch:AVX2 /c /EHsc /std:c++17 "/I$wt" /DJPH_DEBUG_RENDERER /DJPH_OBJECT_STREAM /DJPH_PROFILE_ENABLED "$wt\$tu" "/Fo$out\$name.obj"
	Write-Output "EXIT($tu): $LASTEXITCODE"
}
