[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [string]$Port,

    [int]$BaudRate = 115200,

    [int]$DurationSeconds = 0
)

$serialPort = New-Object System.IO.Ports.SerialPort $Port, $BaudRate, ([System.IO.Ports.Parity]::None), 8, ([System.IO.Ports.StopBits]::One)
$serialPort.ReadTimeout = 500
$serialPort.NewLine = "`r`n"

try {
    $serialPort.Open()
    Write-Host "Serial monitor opened on $Port @ $BaudRate baud"
    Write-Host "Press Ctrl+C to stop."

    $deadline = if ($DurationSeconds -gt 0) {
        (Get-Date).AddSeconds($DurationSeconds)
    } else {
        $null
    }

    while ($true) {
        if ($null -ne $deadline -and (Get-Date) -ge $deadline) {
            break
        }

        try {
            $line = $serialPort.ReadExisting()
            if (-not [string]::IsNullOrEmpty($line)) {
                Write-Host -NoNewline $line
            } else {
                Start-Sleep -Milliseconds 50
            }
        } catch [System.TimeoutException] {
            continue
        }
    }
} finally {
    if ($serialPort.IsOpen) {
        $serialPort.Close()
    }
}
