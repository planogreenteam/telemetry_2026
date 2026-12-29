# Runs InfluxDB in Docker for the ground station and opens it in the browser.
# Usage: powershell -ExecutionPolicy Bypass -File .\start-influxdb.ps1
#
# The first run asks for a login password, sets up the org and buckets that
# telemetry_receiver.py uses, and saves the API token to .env. Later runs just
# start it again. Data is kept in Docker volumes, so it survives restarts.

$Name       = 'influxdb'
$Image      = 'influxdb:2.7'
$Url        = 'http://localhost:8086'
$Org        = 'my-org'
$Username   = 'admin'
$DataVolume = 'influxdb-data'
$ConfVolume = 'influxdb-config'
$MainBucket = 'Default-data'
$Buckets    = 'BMV-data', 'CAN-data', 'BMS-data', 'RTD-data', 'GPS-data'
$EnvFile    = Join-Path $PSScriptRoot '.env'

function Stop-WithError([string]$Message) {
    Write-Host $Message -ForegroundColor Red
    exit 1
}

function Test-DockerRunning {
    docker info 2>$null | Out-Null
    return $LASTEXITCODE -eq 0
}

function Save-Token([string]$Token) {
    # Replace only the INFLUX_TOKEN line; keep anything else in .env.
    $lines = @()
    if (Test-Path $EnvFile) {
        $lines = @(Get-Content $EnvFile | Where-Object { $_ -notmatch '^\s*INFLUX_TOKEN\s*=' })
    }
    $lines += "INFLUX_TOKEN=$Token"
    # No BOM: the receiver would read it as part of the first setting's name.
    [IO.File]::WriteAllLines($EnvFile, [string[]]$lines, (New-Object Text.UTF8Encoding $false))
}

# --- Docker ---
# A terminal opened before Docker was installed does not have it on its PATH, so
# add the all-users and this-user-only install folders.
$env:Path += ";$env:ProgramFiles\Docker\Docker\resources\bin" +
             ";$env:LOCALAPPDATA\Programs\DockerDesktop\resources\bin"
if (-not (Get-Command docker -ErrorAction SilentlyContinue)) {
    Write-Host 'Docker is not installed. Install Docker Desktop with:' -ForegroundColor Red
    Write-Host '    winget install Docker.DockerDesktop'
    Write-Host 'Restart the computer, open Docker Desktop once, then run this script again.'
    exit 1
}

if (-not (Test-DockerRunning)) {
    # Installed for all users, or for this user only.
    $desktop = "$env:ProgramFiles\Docker\Docker\Docker Desktop.exe",
               "$env:LOCALAPPDATA\Programs\DockerDesktop\Docker Desktop.exe" |
        Where-Object { Test-Path $_ } | Select-Object -First 1
    if (-not $desktop) { Stop-WithError 'Docker is not running. Start it, then run this script again.' }
    Write-Host 'Starting Docker Desktop (this can take a minute or two)...'
    Start-Process $desktop
    $deadline = (Get-Date).AddMinutes(3)
    while (-not (Test-DockerRunning)) {
        if ((Get-Date) -gt $deadline) { Stop-WithError 'Docker did not start. Open Docker Desktop and check for a message there.' }
        Start-Sleep -Seconds 3
    }
}

# --- Container ---
$containers = @(docker ps -a --format '{{.Names}}')
$volumes = @(docker volume ls --format '{{.Name}}')

if ($containers -contains $Name) {
    Write-Host 'Starting the existing InfluxDB container...'
    docker start $Name | Out-Null
    if ($LASTEXITCODE -ne 0) { Stop-WithError 'Could not start InfluxDB (see the message above).' }
}
else {
    Write-Host "Downloading $Image..."
    docker pull $Image
    if ($LASTEXITCODE -ne 0) { Stop-WithError 'Download failed. Check your internet connection.' }

    $runArgs = @('run', '-d', '--name', $Name, '--restart', 'unless-stopped',
                 '-p', '127.0.0.1:8086:8086',     # reachable from this computer only
                 '-v', "${DataVolume}:/var/lib/influxdb2",
                 '-v', "${ConfVolume}:/etc/influxdb2")
    $firstSetup = $volumes -notcontains $DataVolume

    if ($firstSetup) {
        do {
            $secure = Read-Host "Choose a password for the '$Username' login (8 to 72 characters)" -AsSecureString
            $password = (New-Object Net.NetworkCredential('', $secure)).Password
        } while ($password.Length -lt 8 -or $password.Length -gt 72)

        $bytes = New-Object byte[] 32
        $rng = [Security.Cryptography.RandomNumberGenerator]::Create()
        $rng.GetBytes($bytes)
        $rng.Dispose()
        $token = -join ($bytes | ForEach-Object { $_.ToString('x2') })

        # "-e NAME" without a value copies it from this process's environment,
        # so special characters in the password need no quoting.
        $settings = @{
            DOCKER_INFLUXDB_INIT_MODE        = 'setup'
            DOCKER_INFLUXDB_INIT_USERNAME    = $Username
            DOCKER_INFLUXDB_INIT_PASSWORD    = $password
            DOCKER_INFLUXDB_INIT_ORG         = $Org
            DOCKER_INFLUXDB_INIT_BUCKET      = $MainBucket
            DOCKER_INFLUXDB_INIT_ADMIN_TOKEN = $token
        }
        foreach ($key in $settings.Keys) {
            [Environment]::SetEnvironmentVariable($key, $settings[$key], 'Process')
            $runArgs += '-e', $key
        }
    }

    docker @runArgs $Image | Out-Null
    $started = $LASTEXITCODE -eq 0
    if ($firstSetup) {
        foreach ($key in $settings.Keys) { [Environment]::SetEnvironmentVariable($key, $null, 'Process') }
    }
    if (-not $started) {
        # Remove the half-made container so the next run starts clean. The
        # volumes go too, but only if this run created them (still empty).
        docker rm -f $Name 2>$null | Out-Null
        if ($firstSetup) { docker volume rm $DataVolume 2>$null | Out-Null }
        Stop-WithError 'Could not start InfluxDB (see the message above). Is another program using port 8086?'
    }
    if ($firstSetup) {
        Save-Token $token
        Write-Host "Saved the API token to $EnvFile"
    }
}

# --- Wait until it answers ---
Write-Host 'Waiting for InfluxDB...'
$deadline = (Get-Date).AddSeconds(90)
while ($true) {
    try {
        if ((Invoke-RestMethod "$Url/health" -TimeoutSec 3).status -eq 'pass') { break }
    } catch { }
    if ((Get-Date) -gt $deadline) { Stop-WithError "InfluxDB is not answering. See: docker logs $Name" }
    Start-Sleep -Seconds 1
}

# --- Buckets (only creates missing ones) ---
$listing = docker exec $Name influx bucket list --org $Org --hide-headers
if ($LASTEXITCODE -ne 0) {
    Write-Host 'Could not check the buckets. Create any missing ones on the Buckets page.' -ForegroundColor Yellow
}
else {
    $existing = @($listing | ForEach-Object { ($_ -split '\s+')[1] })
    foreach ($bucket in $Buckets) {
        if ($existing -contains $bucket) { continue }
        docker exec $Name influx bucket create --name $bucket --org $Org | Out-Null
        if ($LASTEXITCODE -eq 0) { Write-Host "Created bucket $bucket" }
        else { Write-Host "Could not create bucket $bucket" -ForegroundColor Yellow }
    }
}

Write-Host "InfluxDB is running at $Url (username: $Username)" -ForegroundColor Green
Write-Host "To stop it: docker stop $Name"
Start-Process $Url
