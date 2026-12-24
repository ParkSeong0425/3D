param(
    [string]$PortName = 'COM8',
    [ValidateRange(1, 247)][int]$FirstId = 1,
    [ValidateRange(1, 247)][int]$LastId = 247,
    [ValidateRange(30, 3000)][int]$TimeoutMs = 120,
    [switch]$Full
)

$ErrorActionPreference = 'Stop'
if ($FirstId -gt $LastId) { throw 'FirstId must be less than or equal to LastId.' }

function Get-ModbusCrc([byte[]]$Data) {
    $crc = 0xFFFF
    foreach ($value in $Data) {
        $crc = $crc -bxor $value
        for ($bit = 0; $bit -lt 8; $bit++) {
            $lowBit = $crc -band 1
            $crc = $crc -shr 1
            if ($lowBit) { $crc = $crc -bxor 0xA001 }
        }
    }
    return $crc
}

function Read-AimRegister($Port, [int]$DeviceId, [int]$Address) {
    [byte[]]$request = @($DeviceId, 3, ($Address -shr 8), ($Address -band 255), 0, 1, 0, 0)
    $crc = Get-ModbusCrc $request[0..5]
    $request[6] = $crc -band 255
    $request[7] = $crc -shr 8
    $Port.DiscardInBuffer()
    $Port.Write($request, 0, $request.Length)

    [byte[]]$reply = New-Object byte[] 7
    $timer = [Diagnostics.Stopwatch]::StartNew()
    try {
        for ($i = 0; $i -lt $reply.Length; $i++) {
            $remaining = $TimeoutMs - $timer.ElapsedMilliseconds
            if ($remaining -le 0) { return }
            $Port.ReadTimeout = $remaining
            $reply[$i] = $Port.ReadByte()
            if ($i -eq 0 -and $reply[0] -ne $DeviceId) { return }
            if ($i -eq 1 -and $reply[1] -ne 3) { return }
            if ($i -eq 2 -and $reply[2] -ne 2) { return }
        }
    } catch [System.TimeoutException] {
        return
    }

    $crc = Get-ModbusCrc $reply[0..4]
    if ($reply[5] -eq ($crc -band 255) -and $reply[6] -eq ($crc -shr 8)) {
        return ([int]$reply[3] * 256 + [int]$reply[4])
    }
}

$baudRates = @(57600, 115200)
$formats = @(
    @{ Name = '8N2'; Parity = 'None'; StopBits = 'Two' }
    @{ Name = '8N1'; Parity = 'None'; StopBits = 'One' }
)
if ($Full) {
    $baudRates += @(38400, 19200, 9600, 4800, 2400)
    $formats += @(
        @{ Name = '8E1'; Parity = 'Even'; StopBits = 'One' }
        @{ Name = '8O1'; Parity = 'Odd'; StopBits = 'One' }
    )
}

$priorityIds = @(1, 4) | Where-Object { $_ -ge $FirstId -and $_ -le $LastId }
$remainingIds = $FirstId..$LastId | Where-Object { $_ -notin $priorityIds }
$idGroups = @(@{ Ids = $priorityIds }, @{ Ids = $remainingIds })

foreach ($group in $idGroups) {
    if (!$group.Ids) { continue }
    foreach ($baud in $baudRates) {
        foreach ($format in $formats) {
            Write-Host ('Testing {0} {1} {2}, IDs {3} to {4}' -f $PortName, $baud, $format.Name, $group.Ids[0], $group.Ids[-1])
            $port = [System.IO.Ports.SerialPort]::new($PortName, $baud, $format.Parity, 8, $format.StopBits)
            try {
                $port.WriteTimeout = 500
                $port.Open()
                foreach ($deviceId in $group.Ids) {
                    $configuredId = Read-AimRegister $port $deviceId 0x0C00
                    if ($configuredId -ne $deviceId) { continue }

                    Start-Sleep -Milliseconds 20
                    $baudCode = Read-AimRegister $port $deviceId 0x0C02
                    Start-Sleep -Milliseconds 20
                    $formatCode = Read-AimRegister $port $deviceId 0x0C03
                    [pscustomobject]@{
                        Port = $PortName
                        SlaveId = $configuredId
                        BaudRate = $baud
                        SerialFormat = $format.Name
                        H0C_02 = $baudCode
                        H0C_03 = $formatCode
                    } | Format-List
                    return
                }
            } finally {
                $port.Dispose()
            }
        }
    }
}

Write-Warning 'No valid AIM response on the tested IDs and serial settings.'
