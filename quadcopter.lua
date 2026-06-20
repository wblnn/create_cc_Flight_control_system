-- quadcopter.lua
-- 4轴飞行器基础飞控系统 (姿态自稳 + 简单定高)
-- 依赖: CC: Tweaked, Create: Aeronautics, Create: Avionics

-- ================= 1. 配置区 =================
local CONFIG = {
    -- 基础悬停油门 (0-100)，需要根据你的飞机重量调整
    base_throttle = 45, 
    
    -- 电机名称映射 (必须与游戏中外设名称一致，可通过 `peripheral.getNames()` 查看)(T_T)
    -- 假设你的电机在 Avionics 中被识别为 "motor" 类型，或者通过名字区分
    motors = {
        FL = "motor_fl", -- 前左 (顺时针)
        FR = "motor_fr", -- 前右 (逆时针)
        BL = "motor_bl", -- 后左 (逆时针)
        BR = "motor_br", -- 后右 (顺时针)
    },
    
    -- 传感器类型名称 (根据 Create: Avionics 实际注册的外设类型)
    imu_type = "gimbal_sensor",
    alt_type = "altitude_sensor",

    -- 混控方向反转开关 (如果飞机起飞时往反方向翻，修改这里的 true/false)
    invert_pitch = false,
    invert_roll = false,
    invert_yaw = false,

    -- PID 参数 (初始值，必须实机微调！)
    pid_pitch = { kp = 1.5, ki = 0.0, kd = 0.5 },
    pid_roll  = { kp = 1.5, ki = 0.0, kd = 0.5 },
    pid_yaw   = { kp = 2.0, ki = 0.0, kd = 0.0 },
    pid_alt   = { kp = 1.0, ki = 0.05, kd = 0.2 },
    
    -- 目标姿态 (0 为水平)
    target_pitch = 0,
    target_roll = 0,
    target_yaw_rate = 0, -- 偏航通常控制角速度
    target_alt = 15,     -- 目标高度 15 格
}

-- ================= 2. 核心类与函数 =================

-- PID 控制器
local function createPID(kp, ki, kd)
    local pid = {
        kp = kp, ki = ki, kd = kd,
        integral = 0, last_error = 0,
    }
    function pid:update(error, dt)
        self.integral = self.integral + error * dt
        -- 积分限幅 (Anti-windup)
        self.integral = math.max(-30, math.min(30, self.integral))
        local derivative = (error - self.last_error) / dt
        self.last_error = error
        return (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)
    end
    function pid:reset()
        self.integral = 0
        self.last_error = 0
    end
    return pid
end

-- 限制数值范围
local function clamp(val, min, max)
    return math.max(min, math.min(max, val))
end

-- ================= 3. 初始化外设 =================
print("正在初始化外设...")

-- 查找传感器
local imu = peripheral.find(CONFIG.imu_type)
local alt_sensor = peripheral.find(CONFIG.alt_type)

if not imu then error("找不到 IMU/陀螺仪传感器！请检查连接。") end
if not alt_sensor then error("找不到高度传感器！请检查连接。") end

-- 查找电机
local motors = {}
for name, peripheral_name in pairs(CONFIG.motors) do
    local m = peripheral.wrap(peripheral_name)
    if not m then
        -- 如果找不到指定名字，尝试通过类型查找 (作为备用)
        m = peripheral.find("motor", function(n, p) return n == peripheral_name end)
    end
    if not m then error("找不到电机: " .. peripheral_name .. "！请检查名称。") end
    motors[name] = m
end

-- 初始化 PID 控制器
local pitch_pid = createPID(CONFIG.pid_pitch.kp, CONFIG.pid_pitch.ki, CONFIG.pid_pitch.kd)
local roll_pid  = createPID(CONFIG.pid_roll.kp, CONFIG.pid_roll.ki, CONFIG.pid_roll.kd)
local yaw_pid   = createPID(CONFIG.pid_yaw.kp, CONFIG.pid_yaw.ki, CONFIG.pid_yaw.kd)
local alt_pid   = createPID(CONFIG.pid_alt.kp, CONFIG.pid_alt.ki, CONFIG.pid_alt.kd)

-- ================= 4. 主控制循环 =================
print("飞控系统启动！按 Ctrl+T 紧急停止。")
local dt = 0.05 -- 控制频率 20Hz (50ms)
local running = true

-- 紧急停止事件监听
parallel.waitForAny(
function()
    while running do
        local start_time = os.epoch("nano")
        
        -- 1. 读取传感器数据
        -- 假设 IMU 返回包含 pitch, roll, yaw 的 table，或者提供独立方法
        local attitude = imu.getAttitude and imu.getAttitude() or { pitch = imu.getPitch(), roll = imu.getRoll(), yaw = imu.getYaw() }
        local alt_data = alt_sensor.getAltitude and { alt = alt_sensor.getAltitude(), vs = alt_sensor.getVerticalSpeed() } or { alt = alt_sensor.getAlt(), vs = 0 }
        
        local current_pitch = attitude.pitch or 0
        local current_roll = attitude.roll or 0
        local current_yaw_rate = imu.getYawRate and imu.getYawRate() or 0 -- 偏航通常需要角速度
        local current_alt = alt_data.alt or 0
        local current_vs = alt_data.vs or 0

        -- 2. 高度环 (外环) -> 输出目标俯仰角或直接叠加到基础油门
        -- 简单方案：高度误差直接转化为额外的基础油门
        local alt_error = CONFIG.target_alt - current_alt
        local alt_correction = alt_pid:update(alt_error, dt)
        local dynamic_throttle = CONFIG.base_throttle + alt_correction

        -- 3. 姿态环 (内环) -> 输出修正量
        local pitch_err = CONFIG.target_pitch - current_pitch
        local roll_err = CONFIG.target_roll - current_roll
        local yaw_err = CONFIG.target_yaw_rate - current_yaw_rate

        local pitch_out = pitch_pid:update(pitch_err, dt)
        local roll_out = roll_pid:update(roll_err, dt)
        local yaw_out = yaw_pid:update(yaw_err, dt)

        -- 应用反转开关
        if CONFIG.invert_pitch then pitch_out = -pitch_out end
        if CONFIG.invert_roll then roll_out = -roll_out end
        if CONFIG.invert_yaw then yaw_out = -yaw_out end

        -- 4. 混控算法 (X 型布局)
        local fl = dynamic_throttle + pitch_out - roll_out - yaw_out
        local fr = dynamic_throttle + pitch_out + roll_out + yaw_out
        local bl = dynamic_throttle - pitch_out - roll_out + yaw_out
        local br = dynamic_throttle - pitch_out + roll_out - yaw_out

        -- 5. 输出到电机 (限制在 0-100 之间)
        -- 注意：具体的 API 方法名可能是 setTarget, setSpeed, setThrottle 等，请根据实际调整
        local function setMotor(motor, value)
            value = clamp(value, 0, 100)
            if motor.setTargetSpeed then motor.setTargetSpeed(value)
            elseif motor.setSpeed then motor.setSpeed(value)
            elseif motor.setThrottle then motor.setThrottle(value)
            else motor.setTarget(value) end -- 兜底
        end

        setMotor(motors.FL, fl)
        setMotor(motors.FR, fr)
        setMotor(motors.BL, bl)
        setMotor(motors.BR, br)

        -- 6. HUD 显示
        term.clear()
        term.setCursorPos(1, 1)
        print("=== 四轴飞控 v1.0 ===")
        print(string.format("高度: %.1f / %.1f (VS: %.1f)", current_alt, CONFIG.target_alt, current_vs))
        print(string.format("姿态: P:%.1f R:%.1f Y:%.1f", current_pitch, current_roll, current_yaw_rate))
        print(string.format("油门: FL:%.0f FR:%.0f", fl, fr))
        print(string.format("      BL:%.0f BR:%.0f", bl, br))
        print("--------------------")
        print("按 Ctrl+T 紧急停机")

        -- 精确控制循环时间
        local elapsed = (os.epoch("nano") - start_time) / 1e9
        local sleep_time = dt - elapsed
        if sleep_time > 0 then sleep(sleep_time) else sleep(0.01) end
    end
end,
function()
    -- 监听终止事件 (Ctrl+T)
    while true do
        local event = os.pullEvent("key")
        -- CC:T 中 Ctrl+T 会触发 "terminate" 事件，这里用 os.pullEventRaw 捕获
    end
end
)

-- 紧急停机清理
print("\n[紧急停机] 关闭所有电机...")
for _, m in pairs(motors) do
    if m.setTargetSpeed then m.setTargetSpeed(0)
    elseif m.setSpeed then m.setSpeed(0)
    else m.setTarget(0) end
end
print("电机已关闭。")