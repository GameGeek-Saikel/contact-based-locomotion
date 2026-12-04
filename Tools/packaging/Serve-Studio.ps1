# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT

<#
.SYNOPSIS
    Serve the extracted Studio package on loopback and open it in the default browser.
.DESCRIPTION
    A page opened with the local-file protocol cannot read the bundled Demo/Assets, so the
    Studio would start empty. This script serves the package over http://127.0.0.1, where the
    automatic demo bundle and manual imports both read the CC0 packs. Press Ctrl+C to stop.
.PARAMETER Port
    Loopback port. 0 lets the operating system pick a free port.
.PARAMETER Root
    Folder to serve. Defaults to the folder that holds this script.
.PARAMETER NoBrowser
    Serve without opening a browser; the package self-check uses this.
.EXAMPLE
    powershell -ExecutionPolicy Bypass -File Serve-Studio.ps1
#>

[CmdletBinding()]
param(
    [int]$Port = 0,
    [string]$Root = '',
    [switch]$NoBrowser
)

$ErrorActionPreference = 'Stop'

if ([string]::IsNullOrEmpty($Root)) {
    $Root = Split-Path -Parent $MyInvocation.MyCommand.Path
}
$Root = [System.IO.Path]::GetFullPath($Root)
if (-not (Test-Path -LiteralPath $Root -PathType Container)) {
    throw "Studio folder not found: $Root"
}
$separator = [System.IO.Path]::DirectorySeparatorChar
$prefix = $Root.TrimEnd($separator) + $separator

$mime = @{
    '.html' = 'text/html; charset=utf-8'
    '.js'   = 'text/javascript; charset=utf-8'
    '.css'  = 'text/css; charset=utf-8'
    '.json' = 'application/json; charset=utf-8'
    '.glb'  = 'model/gltf-binary'
    '.gltf' = 'model/gltf+json'
    '.png'  = 'image/png'
    '.jpg'  = 'image/jpeg'
    '.svg'  = 'image/svg+xml'
    '.txt'  = 'text/plain; charset=utf-8'
    '.toml' = 'text/plain; charset=utf-8'
    '.md'   = 'text/plain; charset=utf-8'
}

function Send-Response {
    param(
        [System.IO.Stream]$Stream,
        [int]$StatusCode,
        [string]$Reason,
        [string]$ContentType,
        [byte[]]$Body,
        [long]$ContentLength = -1,
        [string]$FilePath = '',
        [bool]$HeadOnly = $false
    )

    if ($ContentLength -lt 0) { $ContentLength = $Body.Length }
    $header = "HTTP/1.1 $StatusCode $Reason`r`nContent-Type: $ContentType`r`nContent-Length: $ContentLength`r`n" +
              "Cache-Control: no-store`r`nConnection: close`r`n`r`n"
    $headerBytes = [System.Text.Encoding]::ASCII.GetBytes($header)
    $Stream.Write($headerBytes, 0, $headerBytes.Length)
    if ($HeadOnly) { return }
    if ($FilePath -ne '') {
        $file = [System.IO.File]::OpenRead($FilePath)
        try { $file.CopyTo($Stream, 65536) } finally { $file.Dispose() }
    } elseif ($Body.Length -gt 0) {
        $Stream.Write($Body, 0, $Body.Length)
    }
}

$listener = New-Object System.Net.Sockets.TcpListener ([System.Net.IPAddress]::Loopback), $Port
$listener.Start()
$actualPort = ([System.Net.IPEndPoint]$listener.LocalEndpoint).Port
$url = "http://127.0.0.1:$actualPort/locomotion-studio.html"

Write-Host "Studio folder: $Root"
Write-Host "Open:         $url"
Write-Host "Press Ctrl+C to stop."
if (-not $NoBrowser) { Start-Process $url | Out-Null }

$textBytes = { param($text) [System.Text.Encoding]::UTF8.GetBytes($text) }

try {
    while ($true) {
        $client = $listener.AcceptTcpClient()
        try {
            $stream = $client.GetStream()
            $reader = New-Object System.IO.StreamReader ($stream, [System.Text.Encoding]::ASCII, $false, 1024, $true)
            $requestLine = $reader.ReadLine()
            while ($true) {
                $line = $reader.ReadLine()
                if (($null -eq $line) -or ($line.Length -eq 0)) { break }
            }
            if ([string]::IsNullOrEmpty($requestLine)) { continue }

            $parts = $requestLine.Split(' ')
            if ($parts.Length -lt 2) { continue }
            $method = $parts[0]
            $target = $parts[1]
            if (($method -ne 'GET') -and ($method -ne 'HEAD')) {
                $body = & $textBytes 'Method Not Allowed'
                Send-Response -Stream $stream -StatusCode 405 -Reason 'Method Not Allowed' -ContentType 'text/plain; charset=utf-8' -Body $body
                continue
            }
            $headOnly = $method -eq 'HEAD'

            $path = ($target -split '\?')[0]
            $path = [System.Uri]::UnescapeDataString($path)
            if ([string]::IsNullOrEmpty($path) -or ($path -eq '/')) { $path = '/locomotion-studio.html' }
            $relative = $path.TrimStart('/').Replace('/', $separator)
            $file = [System.IO.Path]::GetFullPath((Join-Path $Root $relative))
            if (-not $file.StartsWith($prefix, [System.StringComparison]::OrdinalIgnoreCase)) {
                $body = & $textBytes 'Forbidden'
                Send-Response -Stream $stream -StatusCode 403 -Reason 'Forbidden' -ContentType 'text/plain; charset=utf-8' -Body $body
                continue
            }
            if (-not (Test-Path -LiteralPath $file -PathType Leaf)) {
                $body = & $textBytes 'Not Found'
                Send-Response -Stream $stream -StatusCode 404 -Reason 'Not Found' -ContentType 'text/plain; charset=utf-8' -Body $body
                continue
            }

            $extension = [System.IO.Path]::GetExtension($file).ToLowerInvariant()
            $contentType = if ($mime.ContainsKey($extension)) { $mime[$extension] } else { 'application/octet-stream' }
            $length = (Get-Item -LiteralPath $file).Length
            Send-Response -Stream $stream -StatusCode 200 -Reason 'OK' -ContentType $contentType -Body ([byte[]]@()) -ContentLength $length -FilePath $file -HeadOnly $headOnly
        } finally {
            $client.Close()
        }
    }
} finally {
    $listener.Stop()
}
