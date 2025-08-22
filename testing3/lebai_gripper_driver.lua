-- Lebai Gripper Driver for Fairino Robot (Official Command IDs)
-- Version 2.0
-- Implements the official Fairino command IDs (Rcmd3) to control a Lebai gripper.

--[[
  Official Command Mapping (Rcmd3 -> Action):
  1: Initialize Gripper (Maps to Lebai "Find Travel")
  3: Set Position (Rcmd4 is 0-1000, we scale it to 0-100 for Lebai)
  4: Set Speed (Rcmd4 is 1-100)
  5: Set Force (Rcmd4 is 1-100)
  11: Get Current Position
]]

-- Modbus command templates for Lebai Gripper
-- Note: CRC checksums will be calculated dynamically.
local T_INIT = {0x01, 0x06, 0x9C, 0x48, 0x00, 0x01, 0x00, 0x00}      -- Write 1 to 0x9C48 (Find Travel)
local T_SETPOS = {0x01, 0x06, 0x9C, 0x40, 0x00, 0x00, 0x00, 0x00}    -- Write position to 0x9C40
local T_SETSPEED = {0x01, 0x06, 0x9C, 0x4A, 0x00, 0x00, 0x00, 0x00}  -- Write speed to 0x9C4A
local T_SETFORCE = {0x01, 0x06, 0x9C, 0x41, 0x00, 0x00, 0x00, 0x00}  -- Write force to 0x9C41
local T_GETPOS = {0x01, 0x03, 0x9C, 0x45, 0x00, 0x01, 0x00, 0x00}    -- Read current position from 0x9C45

-- Get command from the Python side (Fairino system)
local Rcmd1, Rcmd2, Rcmd3, Rcmd4 = GetGripCmd()

-- Check if there is a command to execute
if (Rcmd1 == 1) then
    local slave_addr = Rcmd2
    local command_id = Rcmd3
    local value = Rcmd4

    -- Command: Initialize (Official ID: 1)
    if (command_id == 1) then
        T_INIT[1] = slave_addr
        T_INIT[7], T_INIT[8] = CrcValue(T_INIT[1], T_INIT[2], T_INIT[3], T_INIT[4], T_INIT[5], T_INIT[6])
        EndTxGripData(T_INIT[1], T_INIT[2], T_INIT[3], T_INIT[4], T_INIT[5], T_INIT[6], T_INIT[7], T_INIT[8])
        DelayMs(10)
        GripStateBack(1) -- Return 1 for success
    end

    -- Command: Set Position (Official ID: 3)
    if (command_id == 3) then
        -- DEBUG: Ignore incoming value and use a fixed one
        local lebai_pos = 50

        T_SETPOS[1] = slave_addr
        T_SETPOS[6] = lebai_pos -- Use the fixed value
        T_SETPOS[7], T_SETPOS[8] = CrcValue(T_SETPOS[1], T_SETPOS[2], T_SETPOS[3], T_SETPOS[4], T_SETPOS[5], T_SETPOS[6])
        EndTxGripData(T_SETPOS[1], T_SETPOS[2], T_SETPOS[3], T_SETPOS[4], T_SETPOS[5], T_SETPOS[6], T_SETPOS[7], T_SETPOS[8])
        DelayMs(10)
        GripStateBack(1) -- Return 1 for success
    end

    -- Command: Set Speed (Official ID: 4)
    if (command_id == 4) then
        T_SETSPEED[1] = slave_addr
        T_SETSPEED[6] = value -- Lebai also uses 0-100 for speed
        T_SETSPEED[7], T_SETSPEED[8] = CrcValue(T_SETSPEED[1], T_SETSPEED[2], T_SETSPEED[3], T_SETSPEED[4], T_SETSPEED[5], T_SETSPEED[6])
        EndTxGripData(T_SETSPEED[1], T_SETSPEED[2], T_SETSPEED[3], T_SETSPEED[4], T_SETSPEED[5], T_SETSPEED[6], T_SETSPEED[7], T_SETSPEED[8])
        DelayMs(10)
        GripStateBack(1) -- Return 1 for success
    end

    -- Command: Set Force (Official ID: 5)
    if (command_id == 5) then
        T_SETFORCE[1] = slave_addr
        T_SETFORCE[6] = value -- Lebai also uses 0-100 for force
        T_SETFORCE[7], T_SETFORCE[8] = CrcValue(T_SETFORCE[1], T_SETFORCE[2], T_SETFORCE[3], T_SETFORCE[4], T_SETFORCE[5], T_SETFORCE[6])
        EndTxGripData(T_SETFORCE[1], T_SETFORCE[2], T_SETFORCE[3], T_SETFORCE[4], T_SETFORCE[5], T_SETFORCE[6], T_SETFORCE[7], T_SETFORCE[8])
        DelayMs(10)
        GripStateBack(1) -- Return 1 for success
    end

    -- Command: Get Current Position (Official ID: 11)
    if (command_id == 11) then
        T_GETPOS[1] = slave_addr
        T_GETPOS[7], T_GETPOS[8] = CrcValue(T_GETPOS[1], T_GETPOS[2], T_GETPOS[3], T_GETPOS[4], T_GETPOS[5], T_GETPOS[6])
        EndTxGripData(T_GETPOS[1], T_GETPOS[2], T_GETPOS[3], T_GETPOS[4], T_GETPOS[5], T_GETPOS[6], T_GETPOS[7], T_GETPOS[8])
        DelayMs(20) -- Reading might need slightly more delay
        
        local len, r_addr, r_func, r_dlen, r_val_h, r_val_l = EndRxGripData()
        
        if (len and len >= 5 and r_dlen == 2) then
            local position = r_val_l -- The position is in the low byte of the data field
            GripStateBack(position) -- Return the read position (0-100)
        else
            GripStateBack(-1) -- Return -1 on error
        end
    end
end