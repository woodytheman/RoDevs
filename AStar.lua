-- FastAStar.lua
-- Drop-in replacement A* module optimized for Roblox

AStar = {
	SIZE = 10,
	-- diagonals allowed by default (change ALLOW_DIAGONALS = false to disallow)
	ALLOW_DIAGONALS = true,
	UseRaycastCache = true,
	MaxIterations = 10000 / 10, -- safety cap to avoid runaway searches
}

-- Build directions (will be scaled by SIZE)
local baseDirs = {
	Vector3.xAxis, Vector3.zAxis,
	-Vector3.xAxis, -Vector3.zAxis,
}

if AStar.ALLOW_DIAGONALS then
	table.insert(baseDirs, Vector3.xAxis + Vector3.zAxis)
	table.insert(baseDirs, -Vector3.xAxis + Vector3.zAxis)
	table.insert(baseDirs, Vector3.xAxis - Vector3.zAxis)
	table.insert(baseDirs, -Vector3.xAxis - Vector3.zAxis)
end

AStar.DIRECTIONS = {}
do
	for i, d in ipairs(baseDirs) do
		local scaled = d * AStar.SIZE
		AStar.DIRECTIONS[i] = {
			Offset = scaled,
			Cost = scaled.Magnitude,
		}
	end
end

-- Utility: Vector3 -> stable key string (rounded to integer multiples of SIZE)
local function VecKey(v)
	return v.X .. "," .. v.Y .. "," .. v.Z
end

function AStar:RoundToNearest(v)
	local s = self.SIZE
	return Vector3.new(
		math.round(v.X / s) * s,
		math.round(v.Y / s) * s,
		math.round(v.Z / s) * s
	)
end

-- ---------- Priority queue (min-heap) ----------
local Heap = {}
Heap.__index = Heap

function Heap.new()
	local self = setmetatable({}, Heap)
	self.data = {}
	self.indexMap = {}
	return self
end

local function heapSwap(h, i, j)
	local di, dj = h.data[i], h.data[j]
	h.data[i], h.data[j] = dj, di
	h.indexMap[ dj.key ] = i
	h.indexMap[ di.key ] = j
end

local function heapSiftUp(h, idx)
	local data = h.data
	while idx > 1 do
		local parent = math.floor(idx / 2)
		if data[idx].f < data[parent].f or (data[idx].f == data[parent].f and data[idx].h < data[parent].h) then
			heapSwap(h, idx, parent)
			idx = parent
		else
			break
		end
	end
	return idx
end

local function heapSiftDown(h, idx)
	local size = #h.data
	while true do
		local left = idx * 2
		local right = left + 1
		local smallest = idx

		if left <= size then
			local a, b = h.data[left], h.data[smallest]
			if a.f < b.f or (a.f == b.f and a.h < b.h) then
				smallest = left
			end
		end

		if right <= size then
			local a, b = h.data[right], h.data[smallest]
			if a.f < b.f or (a.f == b.f and a.h < b.h) then
				smallest = right
			end
		end

		if smallest == idx then break end
		heapSwap(h, idx, smallest)
		idx = smallest
	end
	return idx
end

function Heap:push(node)
	table.insert(self.data, node)
	local idx = #self.data
	self.indexMap[node.key] = idx
	heapSiftUp(self, idx)
end

function Heap:pop()
	if #self.data == 0 then return nil end
	local root = self.data[1]
	local last = table.remove(self.data)
	self.indexMap[root.key] = nil
	if #self.data > 0 then
		self.data[1] = last
		self.indexMap[last.key] = 1
		heapSiftDown(self, 1)
	end
	return root
end

function Heap:getNode(key)
	local idx = self.indexMap[key]
	if idx then return self.data[idx] end
	return nil
end

function Heap:updateKey(key, newG, newF, newParent)
	local idx = self.indexMap[key]
	if not idx then return end
	local node = self.data[idx]
	node.g = newG
	node.f = newF
	node.parent = newParent
	heapSiftUp(self, idx)
end

-- ---------- Heuristic ----------
function AStar:Heuristic(a, b)
	return (math.abs(a.X - b.X) + math.abs(a.Y - b.Y) + math.abs(a.Z - b.Z))
end

-- ---------- Raycast cache ----------
AStar._raycastCache = {}

function AStar:NodeIsTraversable(fromPos, dirIndex)
	local offset = self.DIRECTIONS[dirIndex].Offset

	if self.UseRaycastCache then
		local fromKey = VecKey(fromPos)
		local ck = fromKey .. "|" .. dirIndex
		local cached = self._raycastCache[ck]
		if cached ~= nil then
			return cached
		end

		local ok = not workspace:Raycast(fromPos, offset)
		self._raycastCache[ck] = ok
		return ok
	end

	return not workspace:Raycast(fromPos, offset)
end

-- ---------- Main FindPath ----------
function AStar:FindPath(start, target)
	start = self:RoundToNearest(start)
	target = self:RoundToNearest(target)

	local startKey = VecKey(start)
	local targetKey = VecKey(target)

	if startKey == targetKey then
		return { start }
	end

	local openHeap = Heap.new()
	local closedSet = {}

	-- initial node
	local h0 = self:Heuristic(start, target)
	openHeap:push({
		key = startKey,
		pos = start,
		g = 0,
		h = h0,
		f = h0,
		parent = nil
	})

	local iterations = 0

	while true do
		if iterations > self.MaxIterations then
			return nil
		end
		iterations = iterations + 1

		local current = openHeap:pop()
		if not current then
			return nil
		end

		closedSet[current.key] = current

		if current.key == targetKey then
			local path = {}
			local node = current
			while node do
				table.insert(path, node.pos)
				if node.parent then
					node = closedSet[node.parent] or openHeap:getNode(node.parent)
				else
					node = nil
				end
			end
			-- reverse
			local rev = {}
			for i = #path, 1, -1 do
				rev[#rev+1] = path[i]
			end
			return rev
		end

		-- expand neighbors
		for dirIndex = 1, #self.DIRECTIONS do
			local dirData = self.DIRECTIONS[dirIndex]

			local neighborPos = current.pos + dirData.Offset
			local neighborKey = VecKey(neighborPos)

			if not closedSet[neighborKey] and self:NodeIsTraversable(current.pos, dirIndex) then
				local tentativeG = current.g + dirData.Cost
				local existingNode = openHeap:getNode(neighborKey)
				if existingNode then
					if tentativeG < existingNode.g then
						local newH = existingNode.h
						local newF = tentativeG + newH
						openHeap:updateKey(neighborKey, tentativeG, newF, current.key)
					end
				else
					local h = self:Heuristic(neighborPos, target)
					local f = tentativeG + h
					openHeap:push({
						key = neighborKey,
						pos = neighborPos,
						g = tentativeG,
						h = h,
						f = f,
						parent = current.key
					})
				end
			end
		end
	end
end

return AStar
