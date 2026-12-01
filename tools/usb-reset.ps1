# Restarts the USB hub (or controller) the ST-Link is plugged on, when the probe stops being detected
# (ST-Link LED blinking, "No connected debug probes"), instead of restarting Windows.
# Needs administrator rights: Windows asks for confirmation (UAC).
#
# The device is given in the USB_HUB environment variable (set by usb-reset.bat from start-web.local.bat).
# Find it in Device Manager (hub > Properties > Details > Device instance path), or with:
#   Get-PnpDevice -PresentOnly -Class USB | Select-Object FriendlyName, InstanceId

$hub = $env:USB_HUB
if (-not $hub) {
    Write-Host "USB_HUB is not set: add it to start-web.local.bat, e.g.  set `"USB_HUB=USB\VID_xxxx&PID_xxxx\...`""
    exit 1
}
$log = Join-Path $env:TEMP "usb-reset.log"
Remove-Item $log -ErrorAction SilentlyContinue

# The instance path contains '&': pass the command encoded so that nothing re-parses it
$command = "pnputil /restart-device `"$hub`" *> `"$log`""
$encoded = [Convert]::ToBase64String([Text.Encoding]::Unicode.GetBytes($command))
try {
    Start-Process powershell -Verb RunAs -Wait -WindowStyle Hidden -ArgumentList "-NoProfile -EncodedCommand $encoded"
} catch {
    Write-Host "Not done: administrator rights refused."
    exit 1
}
Get-Content $log -ErrorAction SilentlyContinue
Start-Sleep -Seconds 3
$probes = Get-PnpDevice -PresentOnly | Where-Object { $_.InstanceId -match 'VID_0483' }
if ($probes) {
    Write-Host "ST-Link detected:" ($probes.FriendlyName -join ", ")
} else {
    Write-Host "No ST-Link detected yet: unplug and plug it again, or restart the USB controller."
}
