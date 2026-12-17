-- RbxcharBot (LocalScript, StarterPlayerScripts). Drives the local character through RbxcharScenarios and uploads recordings.
local Players = game:GetService("Players")
local RS = game:GetService("ReplicatedStorage")
local RunService = game:GetService("RunService")
local HttpService = game:GetService("HttpService")

local player = Players.LocalPlayer
local scenarios = require(RS:WaitForChild("RbxcharScenarios"))
local upload = RS:WaitForChild("RbxcharUpload")
local SETTLE, GAP = 0.5, 0.3

local char = player.Character or player.CharacterAdded:Wait()
local hum = char:WaitForChild("Humanoid")
local hrp = char:WaitForChild("HumanoidRootPart")
local pm = player:WaitForChild("PlayerScripts"):WaitForChild("PlayerModule", 3)   -- this place may have none
if pm then require(pm):GetControls():Disable() end
hum.AutoJumpEnabled = false

local function yawOf(cf)
	local l = cf.LookVector
	return math.deg(math.atan2(-l.X, -l.Z))
end
local function v3(v) return { v.X, v.Y, v.Z } end
local function pose()
	return {
		pos = v3(hrp.Position), yaw = yawOf(hrp.CFrame), vel = v3(hrp.AssemblyLinearVelocity),
		state = hum:GetState().Name, floor = hum.FloorMaterial.Name,
	}
end

local cur = nil -- { sc, ts, frames, pending, fired }
-- A key with jump_when_x arms a trigger: the first frame hrp x is past it, jump is held for `hold` seconds.
local function inputAt(sc, ts)
	local k = sc.timeline[1]
	for _, kf in ipairs(sc.timeline) do
		if kf.t <= ts + 1e-9 then k = kf else break end
	end
	local jump = k.jump
	for _, kf in ipairs(sc.timeline) do
		if kf.jump_when_x and kf.t <= ts + 1e-9 then
			if not cur.fired[kf] and hrp.Position.X > kf.jump_when_x then
				cur.fired[kf] = ts + (kf.hold or 0.2)
			end
			local untilT = cur.fired[kf]
			if untilT and ts < untilT - 1e-9 then jump = true end
		end
	end
	return Vector3.new(k.move[1], k.move[2], k.move[3]), jump
end

RunService.RenderStepped:Connect(function()
	if not cur then return end
	local dir, jump = inputAt(cur.sc, cur.ts)
	hum:Move(dir, false)
	hum.Jump = jump
	cur.pending = { t = cur.ts, move = v3(dir), jump = jump }
end)

RunService.Heartbeat:Connect(function(dt)
	if not cur or not cur.pending then return end
	local f = pose()
	f.t, f.dt, f.move, f.jump = cur.pending.t, dt, cur.pending.move, cur.pending.jump
	table.insert(cur.frames, f)
	cur.pending = nil
	cur.ts += dt
end)

local function idle()
	hum:Move(Vector3.zero, false)
	hum.Jump = false
end

for _, sc in ipairs(scenarios) do
	cur = nil
	idle()
	local p = sc.start.position
	hrp.CFrame = CFrame.new(p[1], p[2], p[3]) * CFrame.Angles(0, math.rad(sc.start.yaw), 0)
	hrp.AssemblyLinearVelocity = Vector3.zero
	hrp.AssemblyAngularVelocity = Vector3.zero
	task.wait(SETTLE)
	local rec = {
		name = sc.name,
		rig = {
			RigType = hum.RigType.Name, HipHeight = hum.HipHeight, HRPSize = v3(hrp.Size),
			WalkSpeed = hum.WalkSpeed, JumpHeight = hum.JumpHeight, JumpPower = hum.JumpPower,
			UseJumpPower = hum.UseJumpPower, Gravity = workspace.Gravity,
		},
		start = pose(),
		frames = {},
	}
	cur = { sc = sc, ts = 0, frames = rec.frames, fired = {} }
	while cur.ts < sc.duration do
		RunService.Heartbeat:Wait()
	end
	cur = nil
	idle()
	upload:FireServer((sc.name:gsub("%.", "_")), HttpService:JSONEncode(rec))   -- the sink only takes [%w_] names
	print(("[RbxcharBot] %s: %d frames"):format(sc.name, #rec.frames))
	task.wait(GAP)
end
print("[RbxcharBot] all scenarios done")
