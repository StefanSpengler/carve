-- Carve: finishes an imported model. Roblox drops part colors, materials and pivots and wraps every
-- MeshPart in its own Model. This checks everything before it changes anything, and can run again.
local Carve = {}

-- parts: { name, color, material or material:transparency, size x y z, centre x y z, pivot x y z if it is not the centre }
-- or nil to read them from the mesh names, where carve writes the same: name|color|material|size|centre|pivot
-- asset: id to insert, or nil to use the model called `name` in Workspace. at: where its origin goes, or nil.
function Carve.v4(name: string, asset: number?, at: Vector3?, parts)
	local root
	if asset then
		root = game:GetObjects("rbxassetid://" .. asset)[1]
	else
		for _, c in workspace:GetChildren() do
			if c:IsA("Model") and c.Name == name then root = c end
		end
	end
	assert(root, "carve: no model called " .. name .. " in Workspace")

	local meshes, found, centre, bad = {}, {}, {}, {}
	for _, d in root:GetDescendants() do
		if d:IsA("MeshPart") then meshes[(string.gsub(string.split(d.Name, "|")[1], "_mesh$", ""))] = d end
	end
	if not parts then
		parts = {}
		for _, d in meshes do
			local p = string.split(d.Name, "|")
			assert(#p == 6, `carve: {d.Name} does not say how it should look; build the GLB again with this carve`)
			local row = { p[1], p[2], p[3] }
			for n in string.gmatch(p[4] .. "," .. p[5] .. "," .. p[6], "[^,]+") do table.insert(row, tonumber(n)) end
			table.insert(parts, row)
		end
		table.sort(parts, function(a, b) return a[1] < b[1] end)
	end
	local first
	for i, p in parts do
		local m, size = meshes[p[1]], Vector3.new(p[4], p[5], p[6])
		found[i], centre[i] = m, Vector3.new(p[7], p[8], p[9])
		if not m then
			table.insert(bad, p[1] .. " is missing")
			continue
		end
		first = first or i
		local slack = 0.02 + 0.01 * size.Magnitude
		if (m.Size - size).Magnitude > slack then
			table.insert(bad, `{p[1]} has size {m.Size}, expected {size}`)
		end
		local is, want = found[first].CFrame:PointToObjectSpace(m.Position), centre[i] - centre[first]
		if (is - want).Magnitude > slack then
			table.insert(bad, `{p[1]} is at {is} from {parts[first][1]}, expected {want}`)
		end
	end
	assert(#bad == 0, "carve: nothing changed. " .. table.concat(bad, "; "))
	assert(first, "carve: the model has no parts")

	-- The classic stud texture, tinted by each part's color. Edit or replace CarveStuds to restyle them;
	-- CarveStuds_0.25 is the same with studs a quarter as wide, for small things.
	local service = game:GetService("MaterialService")
	local origin = found[first].CFrame * CFrame.new(-centre[first])
	for i, p in parts do
		local look = string.split(p[3], ":")
		local m, wide = found[i], string.match(look[1], "^Studs([%d.]*)$")
		local studs = wide and (if wide == "" then "CarveStuds" else "CarveStuds_" .. wide)
		if studs and not service:FindFirstChild(studs) then
			local v = Instance.new("MaterialVariant")
			v.Name = studs
			v.BaseMaterial = Enum.Material.Plastic
			v.ColorMap = "rbxassetid://6348166067"
			v.StudsPerTile = tonumber(wide) or 1
			v.Parent = service
		end
		m.Name = p[1]
		m.Color = Color3.fromHex(p[2])
		m.Material = if studs then Enum.Material.Plastic else Enum.Material[look[1]]
		m.MaterialVariant = studs or ""
		m.Transparency = tonumber(look[2]) or 0
		m.PivotOffset = if p[10] then CFrame.new(Vector3.new(p[10], p[11], p[12]) - centre[i]) else CFrame.identity
		m.Anchored = true
		m.Parent = root
	end
	for _, c in root:GetChildren() do
		if c:IsA("Model") and not c:FindFirstChildWhichIsA("BasePart", true) then c:Destroy() end
	end
	root.Name = name
	root.WorldPivot = origin
	if at then root:PivotTo(CFrame.new(at)) end
	if asset then
		root.Parent = workspace
		game:GetService("ContentProvider"):PreloadAsync({ root }) -- so a screenshot right after shows it
	end
	local report = `carve: {name} ok, {#parts} parts`
	print(report)
	return report
end

Carve.v1, Carve.v2, Carve.v3 = Carve.v4, Carve.v4, Carve.v4
return Carve
