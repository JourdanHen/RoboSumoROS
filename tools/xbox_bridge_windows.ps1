param(
    [int]$Slot = 0,
    [int]$Port = 9876,
    [int]$Hz = 50
)

# Descobre IP do WSL Ubuntu-20.04 (alem de 127.0.0.1 para funcionar em NAT ou mirrored)
$targets = @("127.0.0.1")
try {
    $wslIp = (wsl -d Ubuntu-20.04 bash -lc "hostname -I" 2>$null).Trim().Split(" ")[0]
    if ($wslIp -match '^\d+\.\d+\.\d+\.\d+$' -and $wslIp -ne "127.0.0.1") {
        $targets += $wslIp
    }
} catch {}

Add-Type -TypeDefinition @"
using System;
using System.Runtime.InteropServices;

public static class XInputNative {
    [StructLayout(LayoutKind.Sequential)]
    public struct XINPUT_GAMEPAD {
        public ushort wButtons;
        public byte bLeftTrigger;
        public byte bRightTrigger;
        public short sThumbLX;
        public short sThumbLY;
        public short sThumbRX;
        public short sThumbRY;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct XINPUT_STATE {
        public uint dwPacketNumber;
        public XINPUT_GAMEPAD Gamepad;
    }

    [DllImport("xinput1_4.dll")]
    public static extern uint XInputGetState(uint dwUserIndex, out XINPUT_STATE pState);
}
"@

$udp = New-Object System.Net.Sockets.UdpClient
$endpoints = @()
foreach ($ip in $targets) {
    $endpoints += New-Object System.Net.IPEndPoint([System.Net.IPAddress]::Parse($ip), $Port)
}

Write-Host "============================================================" -ForegroundColor Cyan
Write-Host "   PONTE CONTROLE XBOX -> ROS (RoboSumoROS) - ATIVA" -ForegroundColor Cyan
Write-Host "============================================================" -ForegroundColor Cyan
Write-Host (" Destinos UDP : " + ($targets -join ", ") + " (porta $Port @ ${Hz}Hz)")
Write-Host " RT / LT      : Frente / Re (proporcional)"
Write-Host " Analogico X  : Direcao (com RT/LT soltos, gira no proprio eixo!)"
Write-Host " LB / RB      : Alterna bandeira Esquerda / Direita (90 deg <-> 0 deg)"
Write-Host " A ou Y       : Alterna AMBAS as bandeiras juntas"
Write-Host " Start / Back : Largada simultanea (start) / Resetar round (reset)"
Write-Host " Ctrl+C       : Encerrar"
Write-Host "============================================================" -ForegroundColor Cyan

$sleepMs = [Math]::Max(5, [int](1000 / $Hz))
$wasConnected = $false

try {
    while ($true) {
        $st = New-Object XInputNative+XINPUT_STATE
        $res = [XInputNative]::XInputGetState([uint32]$Slot, [ref]$st)
        if ($res -eq 0) {
            if (-not $wasConnected) {
                Write-Host "[OK] Controle conectado no slot $Slot!" -ForegroundColor Green
                $wasConnected = $true
            }
            $gp = $st.Gamepad
            $payload = "$($gp.bRightTrigger),$($gp.bLeftTrigger),$($gp.sThumbLX),$($gp.wButtons)"
            $bytes = [System.Text.Encoding]::ASCII.GetBytes($payload)
            foreach ($ep in $endpoints) {
                [void]$udp.Send($bytes, $bytes.Length, $ep)
            }
        } else {
            if ($wasConnected) {
                Write-Host "[AVISO] Controle desconectado! Aguardando reconexao..." -ForegroundColor Yellow
                $wasConnected = $false
            }
        }
        Start-Sleep -Milliseconds $sleepMs
    }
} finally {
    $udp.Close()
}
