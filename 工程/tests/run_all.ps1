# Windows host tests. The C suites require Visual Studio 2022 Community with MSVC.
$ErrorActionPreference = 'Stop'
$env:PYTHONUTF8 = '1'
Push-Location $PSScriptRoot
try {
    & py -3 -m py_compile ../main.py ../rescue_link.py
    if ($LASTEXITCODE) { throw "Python syntax check failed" }
    & py -3 -m unittest -v test_v2 test_race_bias test_visual_release test_straight_boot test_green_range test_grip3 test_grip4 test_grip5 test_nav1
    if ($LASTEXITCODE) { throw "Python regression tests failed" }
    foreach ($suite in 'test_gyro_cal_host','test_imu_init_host','test_stm32_host') {
        & py -3 "$suite.py"
        if ($LASTEXITCODE) { throw "C host test failed ($suite)" }
    }
} finally {
    Pop-Location
}
