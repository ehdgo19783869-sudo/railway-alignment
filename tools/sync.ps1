# PC용 프로그램(railopt, run_alignment.py, presets)을 웹 버전으로 복사하고 버전 표시를 바꿉니다.
$ErrorActionPreference = 'Stop'
$web = Split-Path -Parent $PSScriptRoot
$src = Join-Path (Split-Path -Parent $web) '철도선형최적화_회사PC설치용\철도선형최적화'
if (-not (Test-Path (Join-Path $src 'railopt'))) { Write-Host "[오류] PC용 프로그램 폴더를 찾지 못했습니다: $src"; exit 1 }
Copy-Item (Join-Path $src 'railopt\*.py') (Join-Path $web 'app\railopt') -Force
Copy-Item (Join-Path $src 'run_alignment.py') (Join-Path $web 'app') -Force
Copy-Item (Join-Path $src 'run_cost.py') (Join-Path $web 'app') -Force
Copy-Item (Join-Path $src 'presets\*.toml') (Join-Path $web 'app\presets') -Force
$v = Get-Date -Format 'yyyy-MM-dd-HHmm'
foreach ($page in 'index.html', 'cost.html') {
  $p = Join-Path $web $page
  if (-not (Test-Path $p)) { continue }
  $t = [IO.File]::ReadAllText($p)
  $t = $t -replace 'const VERSION = "[^"]*";', ('const VERSION = "' + $v + '";')
  [IO.File]::WriteAllText($p, $t, (New-Object Text.UTF8Encoding $false))
}
$listed = Select-String -Path (Join-Path $web 'worker.js') -Pattern '"railopt/[^"]+"' -AllMatches | ForEach-Object { $_.Matches.Value.Trim('"') }
$new = Get-ChildItem (Join-Path $web 'app\railopt\*.py') | ForEach-Object { 'railopt/' + $_.Name } | Where-Object { $listed -notcontains $_ }
Write-Host "복사 끝. 버전 $v"
if ($new) { Write-Host "[주의] worker.js 의 APP_FILES 에 새 파일을 추가하세요: $($new -join ', ')" }
Write-Host 'GitHub 에 올리면(commit, push) 1~2분 뒤 웹에 반영됩니다.'
