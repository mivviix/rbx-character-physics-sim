-- RbxcharSink (Script, ServerScriptService). Forwards uploads to the local `rbxchar studio-sink`.
local HttpService = game:GetService("HttpService")
local RS = game:GetService("ReplicatedStorage")
local upload = RS:WaitForChild("RbxcharUpload")

upload.OnServerEvent:Connect(function(_, name, body)
	if typeof(name) ~= "string" or typeof(body) ~= "string" or not name:match("^[%w_]+$") then return end
	local ok, err = pcall(function()
		return HttpService:PostAsync("http://127.0.0.1:8799/" .. name, body, Enum.HttpContentType.ApplicationJson)
	end)
	if ok then print("[RbxcharSink] sent " .. name) else warn("[RbxcharSink] " .. name .. " failed: " .. tostring(err)) end
end)
