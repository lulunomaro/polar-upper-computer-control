<#
  nuc.ps1 —— 哨兵 NUC (NXROBO Spark) 快捷操作

  用法:
    .\nuc.ps1                     进入 NUC 的 shell
    .\nuc.ps1 ps                  容器状态
    .\nuc.ps1 logs [行数]         容器日志（默认 50 行）
    .\nuc.ps1 follow              实时日志
    .\nuc.ps1 nodes               ROS2 节点列表
    .\nuc.ps1 topics              ROS2 话题列表
    .\nuc.ps1 state <话题>        看某个话题（默认 /sentry/gimbal/state）
    .\nuc.ps1 rc                  看遥控器数据
    .\nuc.ps1 imu                 看姿态 + 温度
    .\nuc.ps1 params <节点>        列出节点参数
    .\nuc.ps1 set <节点> <参数> <值>   热更新参数
    .\nuc.ps1 tune <参数...>       转发给 sentry-tune
    .\nuc.ps1 restart             重启容器
    .\nuc.ps1 usb                 NUC 上的 USB 设备
    .\nuc.ps1 shell              在容器内开 shell

  ★ 改代码后一键推送 + 重编（不重建镜像、不传镜像）:
    .\nuc.ps1 push                把 ros2_ws/src 传上去并在 NUC 上编译 (约 40 秒)
    .\nuc.ps1 push clean          先清增量缓存再全量编译

  ★ 刷 C 板固件（跟镜像无关）:
    .\nuc.ps1 yaw-test [target] 一键 yaw-only 回中测试（默认 0.25N·m，可传第二参数）（自动编译/采集/分析/落闸）
    .\nuc.ps1 pitch-test          一键 pitch-only 0.5N·m 重力保持测试（yaw 输出为 0）
    .\nuc.ps1 pitch-step [step]   一键 pitch 小角度阶跃测试（默认 +0.1 rad）
    .\nuc.ps1 pitch-id [torque] [rate] [span]   一键 pitch 重力前馈辨识（慢斜坡，默认 1.0 N·m / 0.02 rad/s / -0.40 rad）
    .\nuc.ps1 autoaim-test [torque] [dur]        阶段①假自瞄联调（需遥控器 SC 上档）
    .\nuc.ps1 cbfw <路径.dfu>     把 .dfu 传上去并用 dfu-util 刷（C 板需已在 DFU 模式）
#>
[CmdletBinding()]
param(
    [Parameter(Position=0)][string]$Cmd = 'ssh',
    [Parameter(Position=1, ValueFromRemainingArguments=$true)][string[]]$Rest,
    # 台架旁路（遥控器没电/不想插遥控器时用，跳过 SC 档位检查）
    #   用法: .\nuc.ps1 pitch-step -0.05 1.0 -NoRc
    [switch]$NoRc
)
$ErrorActionPreference = 'Stop'
$HOST_ = 'nuc'
$CT    = 'sentry-rmcs'
$WS    = 'source /opt/sentry_ws/install/setup.bash'
$ROOT  = $PSScriptRoot
$RC_ARG = if ($NoRc -or ($Rest -contains '-NoRc') -or ($Rest -contains '--no-rc')) { ' --no-rc' } else { '' }

# 原生命令的 stderr 不要变成 terminating error（否则 docker 一句 warning 就中断流程）
$PSNativeCommandUseErrorActionPreference = $false

# NUC 的 ssh 偶发瞬时报连接阶段的 Permission denied（本地网络栈/限流，不是认证失败）。
# 这类失败一定发生在建立连接阶段，远端什么都没执行，所以重试是安全的；
# 已经跑起来的命令不会重放。
function Invoke-Nuc([string]$bash) {
    for ($i = 1; $i -le 6; $i++) {
        $out = & ssh $HOST_ $bash 2>&1
        $code = $LASTEXITCODE
        if ($code -eq 0) { $out; return }
        if ($i -lt 6 -and (($out -join ' ') -match 'port 22: Permission denied|Connection closed|Connection timed out|Connection refused|kex_exchange_identification|Connection reset')) {
            Write-Host ('   [ssh 连接失败，重试 {0}/3 ...]' -f $i) -ForegroundColor DarkYellow
            Start-Sleep -Seconds 3
            continue
        }
        # 重试也失败: 必须响亮失败, 绝不带着没生效的命令继续跑。
        # 2026-09-21 踩过: sed 设置 SENTRY_ENABLED 被网络抖动打断, 容器
        # 就用旧节点集合起来, 脚本等不到 gimbal state 白跑一轮。
        throw ('ssh 命令失败(退出码 {0}): {1}' -f $code, (($out -join ' ').Trim()))
    }
}

function Invoke-Scp([string[]]$ScpArgs) {
    for ($i = 1; $i -le 6; $i++) {
        $out = & scp @ScpArgs 2>&1
        $code = $LASTEXITCODE
        if ($code -eq 0) { $out; return }
        if ($i -lt 6 -and (($out -join ' ') -match 'port 22: Permission denied|Connection closed|Connection timed out|Connection refused|Connection reset')) {
            Write-Host ('   [scp 连接失败，重试 {0}/3 ...]' -f $i) -ForegroundColor DarkYellow
            Start-Sleep -Seconds 3
            continue
        }
        throw ('scp 失败(退出码 {0}): {1}' -f $code, (($out -join ' ').Trim()))
    }
}

switch ($Cmd.ToLower()) {
    'ssh'      { ssh $HOST_ }
    'shell'    { ssh -t $HOST_ "docker exec -it $CT bash" }
    'ps'       { Invoke-Nuc "docker ps --filter name=$CT --format 'table {{.Names}}\t{{.Status}}\t{{.Image}}'" }
    'logs'     { $n = if ($Rest) { $Rest[0] } else { '50' }
                 Invoke-Nuc "docker logs --tail $n $CT 2>&1" }
    'follow'   { ssh -t $HOST_ "docker logs -f --tail 30 $CT" }
    'nodes'    { Invoke-Nuc "docker exec $CT bash -lc '$WS && ros2 node list'" }
    'topics'   { Invoke-Nuc "docker exec $CT bash -lc '$WS && ros2 topic list'" }
    'state'    { $t = if ($Rest) { $Rest[0] } else { '/sentry/gimbal/state' }
                 Invoke-Nuc "docker exec $CT bash -lc '$WS && timeout 5 ros2 topic echo $t --once'" }
    'rc'       { Invoke-Nuc "docker exec $CT bash -lc '$WS && timeout 5 ros2 topic echo /sentry/remote_control --once'" }
    'imu'      { Invoke-Nuc "docker exec $CT bash -lc '$WS && timeout 5 ros2 topic echo /sentry/attitude --once'" }
    'params'   { if (-not $Rest) { throw '用法: .\nuc.ps1 params <节点名>' }
                 Invoke-Nuc "docker exec $CT bash -lc '$WS && ros2 param list /$($Rest[0])'" }
    'set'      { if ($Rest.Count -lt 3) { throw '用法: .\nuc.ps1 set <节点> <参数> <值>' }
                 Invoke-Nuc "docker exec $CT bash -lc '$WS && ros2 param set /$($Rest[0]) $($Rest[1]) $($Rest[2])'" }
    'tune'     { Invoke-Nuc "docker exec $CT bash -lc '$WS && sentry-tune $($Rest -join ' ')'" }
    'safe'     { Invoke-Nuc "cd ~/sentry-rmcs-deploy && bash sentry-safe-off.sh" }
    'start'    { Invoke-Nuc "cd ~/sentry-rmcs-deploy/docker && docker compose up -d --force-recreate && docker compose ps" }
    'restart'  { Invoke-Nuc "cd ~/sentry-rmcs-deploy/docker && docker compose restart && docker compose ps" }
    'usb'      { Invoke-Nuc 'lsusb | grep -E "a11c|0483" || lsusb' }

    'push' {
        $src = Join-Path $ROOT 'sentry-rmcs\ros2_ws\src'
        $docker = Join-Path $ROOT 'sentry-rmcs\docker'
        $safe = Join-Path $ROOT 'sentry-rmcs\sentry-safe-off.sh'
        if (-not (Test-Path $src)) { throw "找不到源码目录: $src" }
        if (-not (Test-Path $safe)) { throw "找不到安全脚本: $safe" }
        Write-Host ">> 先安全落闸（如 NUC 上已有旧容器，先停掉）" -ForegroundColor Yellow
        Invoke-Nuc "test -f ~/sentry-rmcs-deploy/sentry-safe-off.sh && bash ~/sentry-rmcs-deploy/sentry-safe-off.sh || true" | Out-Null
        Write-Host ">> 推送源码到 NUC（约 0.5 MB）" -ForegroundColor Cyan
        Invoke-Scp @("-r", "$src\*", "${HOST_}:~/sentry-rmcs-deploy/src/") | Out-Null
        Write-Host ">> 同步安全配置（compose/.env/rebuild/safe-off）" -ForegroundColor Cyan
        Invoke-Scp @("$docker\docker-compose.yml", "$docker\.env", "${HOST_}:~/sentry-rmcs-deploy/docker/") | Out-Null
        Invoke-Scp @("$docker\rebuild.sh", "${HOST_}:~/sentry-rmcs-deploy/rebuild.sh") | Out-Null
        Invoke-Scp @("$safe", "${HOST_}:~/sentry-rmcs-deploy/sentry-safe-off.sh") | Out-Null
        Invoke-Nuc "chmod +x ~/sentry-rmcs-deploy/rebuild.sh ~/sentry-rmcs-deploy/sentry-safe-off.sh" | Out-Null
        $rebuildArgs = @()
        if ($Rest -contains 'clean') { $rebuildArgs += '--clean' }
        if ($Rest -contains 'start') { $rebuildArgs += '--start' }
        Write-Host ">> 在 NUC 上编译（默认不启动容器）" -ForegroundColor Cyan
        Invoke-Nuc "cd ~/sentry-rmcs-deploy && ./rebuild.sh $($rebuildArgs -join ' ')"
    }

    'yaw-test' {
        $target = if ($Rest.Count -ge 1) { $Rest[0] } else { '1.747971' }
        $torque = if ($Rest.Count -ge 2) { $Rest[1] } else { '0.25' }
        Write-Host ">> 先同步并编译最新代码" -ForegroundColor Cyan
        & $PSCommandPath push
        $test = Join-Path $ROOT 'sentry-rmcs\ros2_ws\src\sentry_tuner\sentry_tuner\yaw_return_test.py'
        if (-not (Test-Path $test)) { throw "找不到自动化脚本: $test" }
        try {
            Write-Host ">> 启动 yaw-only 测试容器" -ForegroundColor Cyan
            # 一条链: 设置 + 校验 + 启动; 任何一步失败都抛异常(不会再静默用旧配置起容器)
            Invoke-Nuc "sed -i 's/^SENTRY_ENABLED=.*/SENTRY_ENABLED=bridge,imu,gimbal/' ~/sentry-rmcs-deploy/docker/.env && grep -q '^SENTRY_ENABLED=bridge,imu,gimbal' ~/sentry-rmcs-deploy/docker/.env && cd ~/sentry-rmcs-deploy/docker && docker compose up -d --force-recreate"
            Invoke-Scp @("$test", "${HOST_}:~/sentry-rmcs-deploy/yaw_return_test.py") | Out-Null
            Invoke-Nuc "docker cp ~/sentry-rmcs-deploy/yaw_return_test.py ${CT}:/tmp/yaw_return_test.py"
            Invoke-Nuc "docker exec $CT bash -lc '$WS && python3 /tmp/yaw_return_test.py --target-yaw-mid $target --duration 5 --max-torque $torque --confirm-bench$RC_ARG'"
        }
        finally {
            try {
                Invoke-Nuc "mkdir -p ~/sentry-rmcs-deploy/data && docker cp ${CT}:/tmp/yaw_return_test.csv ~/sentry-rmcs-deploy/data/yaw_return_test.csv" | Out-Null
                $localData = Join-Path $ROOT 'build_artifacts\yaw_return_test.csv'
                New-Item -ItemType Directory -Force -Path (Split-Path $localData) | Out-Null
                Invoke-Scp @("${HOST_}:~/sentry-rmcs-deploy/data/yaw_return_test.csv", "$localData") | Out-Null
                Write-Host ">> 测试 CSV: $localData" -ForegroundColor Cyan
            } catch {
                Write-Host ">> 未能复制测试 CSV: $($_.Exception.Message)" -ForegroundColor Yellow
            }
            Write-Host ">> 测试结束，安全落闸" -ForegroundColor Yellow
            try { Invoke-Nuc "cd ~/sentry-rmcs-deploy && bash sentry-safe-off.sh" }
            catch { Write-Host ">> WARN: 落闸命令未能确认，请手动核对: $($_.Exception.Message)" -ForegroundColor Red }
        }
    }

    'pitch-test' {
        Write-Host ">> 先同步并编译最新代码" -ForegroundColor Cyan
        & $PSCommandPath push
        $test = Join-Path $ROOT 'sentry-rmcs\ros2_ws\src\sentry_tuner\sentry_tuner\pitch_hold_test.py'
        if (-not (Test-Path $test)) { throw "找不到自动化脚本: $test" }
        try {
            Write-Host ">> 启动 pitch-only 测试容器" -ForegroundColor Cyan
            # 一条链: 设置 + 校验 + 启动; 任何一步失败都抛异常(不会再静默用旧配置起容器)
            Invoke-Nuc "sed -i 's/^SENTRY_ENABLED=.*/SENTRY_ENABLED=bridge,imu,gimbal/' ~/sentry-rmcs-deploy/docker/.env && grep -q '^SENTRY_ENABLED=bridge,imu,gimbal' ~/sentry-rmcs-deploy/docker/.env && cd ~/sentry-rmcs-deploy/docker && docker compose up -d --force-recreate"
            Invoke-Scp @("$test", "${HOST_}:~/sentry-rmcs-deploy/pitch_hold_test.py") | Out-Null
            Invoke-Nuc "docker cp ~/sentry-rmcs-deploy/pitch_hold_test.py ${CT}:/tmp/pitch_hold_test.py"
            Invoke-Nuc "docker exec $CT bash -lc '$WS && python3 /tmp/pitch_hold_test.py --duration 5 --max-torque 0.5 --confirm-bench$RC_ARG'"
        }
        finally {
            try {
                Invoke-Nuc "mkdir -p ~/sentry-rmcs-deploy/data && docker cp ${CT}:/tmp/pitch_hold_test.csv ~/sentry-rmcs-deploy/data/pitch_hold_test.csv" | Out-Null
                $localData = Join-Path $ROOT 'build_artifacts\pitch_hold_test.csv'
                New-Item -ItemType Directory -Force -Path (Split-Path $localData) | Out-Null
                Invoke-Scp @("${HOST_}:~/sentry-rmcs-deploy/data/pitch_hold_test.csv", "$localData") | Out-Null
                Write-Host ">> 测试 CSV: $localData" -ForegroundColor Cyan
            } catch {
                Write-Host ">> 未能复制测试 CSV: $($_.Exception.Message)" -ForegroundColor Yellow
            }
            Write-Host ">> 测试结束，安全落闸" -ForegroundColor Yellow
            try { Invoke-Nuc "cd ~/sentry-rmcs-deploy && bash sentry-safe-off.sh" }
            catch { Write-Host ">> WARN: 落闸命令未能确认，请手动核对: $($_.Exception.Message)" -ForegroundColor Red }
        }
    }

    'pitch-step' {
        $step = if ($Rest.Count -ge 1) { $Rest[0] } else { '0.1' }
        $torque = if ($Rest.Count -ge 2) { $Rest[1] } else { '0.5' }
        # 可选第 3 个参数：pitch 角速度环 Kp 覆盖（默认 0.23712，原车标定值）
        #   .\nuc.ps1 pitch-step -0.15 1.2 -NoRc 0.5
        $kp = if ($Rest.Count -ge 3) { ' --pitch-kp ' + $Rest[2] } else { '' }
        Write-Host ">> 先同步并编译最新代码" -ForegroundColor Cyan
        & $PSCommandPath push
        $test = Join-Path $ROOT 'sentry-rmcs\ros2_ws\src\sentry_tuner\sentry_tuner\pitch_step_test.py'
        if (-not (Test-Path $test)) { throw "找不到自动化脚本: $test" }
        try {
            Write-Host ">> 启动 pitch-step 测试容器" -ForegroundColor Cyan
            # 一条链: 设置 + 校验 + 启动; 任何一步失败都抛异常(不会再静默用旧配置起容器)
            Invoke-Nuc "sed -i 's/^SENTRY_ENABLED=.*/SENTRY_ENABLED=bridge,imu,gimbal/' ~/sentry-rmcs-deploy/docker/.env && grep -q '^SENTRY_ENABLED=bridge,imu,gimbal' ~/sentry-rmcs-deploy/docker/.env && cd ~/sentry-rmcs-deploy/docker && docker compose up -d --force-recreate"
            Invoke-Scp @("$test", "${HOST_}:~/sentry-rmcs-deploy/pitch_step_test.py") | Out-Null
            Invoke-Nuc "docker cp ~/sentry-rmcs-deploy/pitch_step_test.py ${CT}:/tmp/pitch_step_test.py"
            Invoke-Nuc "docker exec $CT bash -lc '$WS && python3 /tmp/pitch_step_test.py --step $step --torque $torque --confirm-bench$RC_ARG$kp'"
        }
        finally {
            try {
                Invoke-Nuc "mkdir -p ~/sentry-rmcs-deploy/data && docker cp ${CT}:/tmp/pitch_step_test.csv ~/sentry-rmcs-deploy/data/pitch_step_test.csv" | Out-Null
                $localData = Join-Path $ROOT 'build_artifacts\pitch_step_test.csv'
                New-Item -ItemType Directory -Force -Path (Split-Path $localData) | Out-Null
                Invoke-Scp @("${HOST_}:~/sentry-rmcs-deploy/data/pitch_step_test.csv", "$localData") | Out-Null
                Write-Host ">> 测试 CSV: $localData" -ForegroundColor Cyan
            } catch {
                Write-Host ">> 未能复制测试 CSV: $($_.Exception.Message)" -ForegroundColor Yellow
            }
            Write-Host ">> 测试结束，安全落闸" -ForegroundColor Yellow
            try { Invoke-Nuc "cd ~/sentry-rmcs-deploy && bash sentry-safe-off.sh" }
            catch { Write-Host ">> WARN: 落闸命令未能确认，请手动核对: $($_.Exception.Message)" -ForegroundColor Red }
        }
    }

    'pitch-id' {
        # pitch 重力前馈辨识：慢斜坡（绝不用阶跃），最多 torque N·m
        #   .\nuc.ps1 pitch-id 1.0 0.02 -0.40 -NoRc
        $torque = if ($Rest.Count -ge 1 -and $Rest[0] -notlike '-*') { $Rest[0] } else { '1.0' }
        $rate   = if ($Rest.Count -ge 2) { $Rest[1] } else { '0.02' }
        $span   = if ($Rest.Count -ge 3) { $Rest[2] } else { '-0.40' }
        Write-Host ">> 先同步并编译最新代码" -ForegroundColor Cyan
        & $PSCommandPath push
        $test = Join-Path $ROOT 'sentry-rmcs\ros2_ws\src\sentry_tuner\sentry_tuner\pitch_gravity_id.py'
        if (-not (Test-Path $test)) { throw "找不到辨识脚本: $test" }
        try {
            Write-Host ">> 启动 pitch 重力辨识容器（慢斜坡 $rate rad/s，力矩上限 $torque N·m）" -ForegroundColor Cyan
            # 一条链: 设置 + 校验 + 启动; 任何一步失败都抛异常(不会再静默用旧配置起容器)
            Invoke-Nuc "sed -i 's/^SENTRY_ENABLED=.*/SENTRY_ENABLED=bridge,imu,gimbal/' ~/sentry-rmcs-deploy/docker/.env && grep -q '^SENTRY_ENABLED=bridge,imu,gimbal' ~/sentry-rmcs-deploy/docker/.env && cd ~/sentry-rmcs-deploy/docker && docker compose up -d --force-recreate"
            Invoke-Scp @("$test", "${HOST_}:~/sentry-rmcs-deploy/pitch_gravity_id.py") | Out-Null
            Invoke-Nuc "docker cp ~/sentry-rmcs-deploy/pitch_gravity_id.py ${CT}:/tmp/pitch_gravity_id.py"
            Invoke-Nuc "docker exec $CT bash -lc '$WS && python3 /tmp/pitch_gravity_id.py --span $span --ramp-rate $rate --max-torque $torque --confirm-bench$RC_ARG'"
        }
        finally {
            try {
                Invoke-Nuc "mkdir -p ~/sentry-rmcs-deploy/data && docker cp ${CT}:/tmp/pitch_gravity_id.csv ~/sentry-rmcs-deploy/data/pitch_gravity_id.csv" | Out-Null
                $localData = Join-Path $ROOT 'build_artifacts\pitch_gravity_id.csv'
                New-Item -ItemType Directory -Force -Path (Split-Path $localData) | Out-Null
                Invoke-Scp @("${HOST_}:~/sentry-rmcs-deploy/data/pitch_gravity_id.csv", "$localData") | Out-Null
                Write-Host ">> 辨识 CSV: $localData" -ForegroundColor Cyan
            } catch {
                Write-Host ">> 未能复制辨识 CSV: $($_.Exception.Message)" -ForegroundColor Yellow
            }
            Write-Host ">> 测试结束，安全落闸" -ForegroundColor Yellow
            try { Invoke-Nuc "cd ~/sentry-rmcs-deploy && bash sentry-safe-off.sh" }
            catch { Write-Host ">> WARN: 落闸命令未能确认，请手动核对: $($_.Exception.Message)" -ForegroundColor Red }
        }
    }

    'autoaim-test' {
        # 阶段① 假自瞄：不需要相机/RMCS 依赖，直接发 /sentry/command 验证自瞄全链路。
        #   前提：遥控器开机 + SC 拨到上档（sw==1 才进 MODE_AUTO_AIM）
        $torque = if ($Rest.Count -ge 1 -and $Rest[0] -notlike '-*') { $Rest[0] } else { '1.0' }
        $dur    = if ($Rest.Count -ge 2) { $Rest[1] } else { '12' }
        Write-Host ">> 先同步并编译最新代码" -ForegroundColor Cyan
        & $PSCommandPath push
        $test = Join-Path $ROOT 'sentry-rmcs\ros2_ws\src\sentry_tuner\sentry_tuner\autoaim_fake_test.py'
        if (-not (Test-Path $test)) { throw "找不到假自瞄脚本: $test" }
        try {
            Write-Host ">> 启动自瞄联调容器（bridge,imu,gimbal；力矩上限 $torque N·m）" -ForegroundColor Cyan
            Invoke-Nuc "sed -i 's/^SENTRY_ENABLED=.*/SENTRY_ENABLED=bridge,imu,gimbal/' ~/sentry-rmcs-deploy/docker/.env && grep -q '^SENTRY_ENABLED=bridge,imu,gimbal' ~/sentry-rmcs-deploy/docker/.env && cd ~/sentry-rmcs-deploy/docker && docker compose up -d --force-recreate"
            Invoke-Scp @("$test", "${HOST_}:~/sentry-rmcs-deploy/autoaim_fake_test.py") | Out-Null
            Invoke-Nuc "docker cp ~/sentry-rmcs-deploy/autoaim_fake_test.py ${CT}:/tmp/autoaim_fake_test.py"
            Write-Host ">> 请确保：遥控器已开、SC 已拨到【上档】" -ForegroundColor Yellow
            Invoke-Nuc "docker exec $CT bash -lc '$WS && python3 /tmp/autoaim_fake_test.py --duration $dur --max-torque $torque --confirm-bench$RC_ARG'"
        }
        finally {
            Write-Host ">> 测试结束，安全落闸" -ForegroundColor Yellow
            try { Invoke-Nuc "cd ~/sentry-rmcs-deploy && bash sentry-safe-off.sh" }
            catch { Write-Host ">> WARN: 落闸命令未能确认，请手动核对: $($_.Exception.Message)" -ForegroundColor Red }
        }
    }

    'cbfw' {        if (-not $Rest) { throw '用法: .\nuc.ps1 cbfw <路径.dfu>   (C 板需已在 DFU 模式)' }
        $f = $Rest[0]
        if (-not (Test-Path $f)) { throw "找不到固件: $f" }
        $name = [IO.Path]::GetFileName($f)
        Write-Host ">> 传固件 $name" -ForegroundColor Cyan
        Invoke-Scp @("$f", "${HOST_}:~/sentry-rmcs-deploy/firmware/$name") | Out-Null
        Write-Host ">> dfu-util 刷写" -ForegroundColor Cyan
        Invoke-Nuc "cd ~/sentry-rmcs-deploy && echo spark | sudo -S dfu-util -d a11c:d401 -a 0 -D firmware/$name"
    }

    default    { throw "未知命令: $Cmd" }
}