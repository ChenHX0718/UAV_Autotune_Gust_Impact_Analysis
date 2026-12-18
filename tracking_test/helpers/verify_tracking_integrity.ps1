param(
    [Parameter(Mandatory)][string]$OriginalProject,
    [Parameter(Mandatory)][string]$TrackingRoot
)

$ErrorActionPreference = 'Stop'
$tracking = Get-Item -LiteralPath $TrackingRoot
$copy = $tracking.Parent
$original = Get-Item -LiteralPath $OriginalProject
if ($tracking.Name -ne 'tracking_test' -or $copy.FullName -eq $original.FullName) {
    throw 'Expected tracking_test in a separate project copy.'
}
$configs = Join-Path $tracking.FullName 'configs'
$before = Import-Csv -LiteralPath (Join-Path $configs '工程_SHA256_测试前.csv')
$bin = Import-Csv -LiteralPath (Join-Path $configs '实飞日志_SHA256_测试前.csv')
function Hash-OrMissing([string]$path) {
    if (Test-Path -LiteralPath $path -PathType Leaf) {
        (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash
    } else {
        'MISSING'
    }
}

$rows = foreach ($row in $before) {
    $sourceHash = Hash-OrMissing (Join-Path $original.FullName $row.RelativePath)
    $copyHash = Hash-OrMissing (Join-Path $copy.FullName $row.RelativePath)
    [pscustomobject]@{
        RelativePath = $row.RelativePath
        BeforeSourceSHA256 = $row.SourceSHA256
        AfterSourceSHA256 = $sourceHash
        BeforeCopySHA256 = $row.CopySHA256
        AfterCopySHA256 = $copyHash
        OriginalUnchanged = $sourceHash -eq $row.SourceSHA256
        CopyUnchanged = $copyHash -eq $row.CopySHA256
    }
}
$rows | Export-Csv -NoTypeInformation -Encoding utf8BOM -LiteralPath (Join-Path $configs '工程_SHA256_测试后.csv')
$known = @{}
foreach ($row in $before) {
    $known[$row.RelativePath] = $true
}
$added = foreach ($project in $original, $copy) {
    foreach ($item in (Get-ChildItem -LiteralPath $project.FullName -Recurse -Force -File)) {
        $relative = $item.FullName.Substring($project.FullName.Length + 1)
        if (!$known.ContainsKey($relative) -and !($project.FullName -eq $copy.FullName -and $relative.StartsWith('tracking_test\'))) {
            [pscustomobject]@{Project = $project.FullName; RelativePath = $relative}
        }
    }
}
$binSource = Hash-OrMissing $bin.Original
$binCopy = Hash-OrMissing $bin.Copy
$logCheck = [pscustomobject]@{
    Original = $bin.Original
    Copy = $bin.Copy
    BeforeOriginalSHA256 = $bin.SourceSHA256
    AfterOriginalSHA256 = $binSource
    BeforeCopySHA256 = $bin.CopySHA256
    AfterCopySHA256 = $binCopy
    OriginalUnchanged = $binSource -eq $bin.SourceSHA256
    CopyUnchanged = $binCopy -eq $bin.CopySHA256
}
$logCheck | Export-Csv -NoTypeInformation -Encoding utf8BOM -LiteralPath (Join-Path $configs '实飞日志_SHA256_测试后.csv')
$summary = [pscustomobject]@{
    OriginalProject = $original.FullName
    CopiedProject = $copy.FullName
    FilesChecked = @($rows).Count
    SourceChanged = @($rows | Where-Object { !$_.OriginalUnchanged }).Count
    CopyChanged = @($rows | Where-Object { !$_.CopyUnchanged }).Count
    AdditionalOutsideTrackingTest = @($added | Where-Object { $_ })
    OriginalBinUnchanged = $logCheck.OriginalUnchanged
    CopiedBinUnchanged = $logCheck.CopyUnchanged
    CheckedAt = (Get-Date -Format o)
}
$json = $summary | ConvertTo-Json -Depth 4
$json | Set-Content -Encoding utf8 -LiteralPath (Join-Path $configs '完整性核对汇总.json')
$json
