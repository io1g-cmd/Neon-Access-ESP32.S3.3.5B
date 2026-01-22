# One-click upload to GitHub script
# Usage: .\upload-to-github.ps1

$repoUrl = "https://github.com/io1g-cmd/Neon-Access-ESP32.S3.3.5B.git"
$branch = "main"

Write-Host "=== Neon-Access GitHub Upload Script ===" -ForegroundColor Cyan
Write-Host ""

# Check if git is installed
try {
    $gitVersion = git --version
    Write-Host "✓ Git found: $gitVersion" -ForegroundColor Green
} catch {
    Write-Host "✗ Git not found! Please install Git first." -ForegroundColor Red
    exit 1
}

# Navigate to project directory
$projectDir = $PSScriptRoot
Set-Location $projectDir
Write-Host "Working directory: $projectDir" -ForegroundColor Yellow
Write-Host ""

# Initialize git if not already initialized
if (-not (Test-Path ".git")) {
    Write-Host "Initializing git repository..." -ForegroundColor Yellow
    git init
    git branch -M main
    Write-Host "✓ Git repository initialized" -ForegroundColor Green
} else {
    Write-Host "✓ Git repository already exists" -ForegroundColor Green
}

# Check remote
$remoteExists = git remote | Select-String -Pattern "origin"
if (-not $remoteExists) {
    Write-Host "Adding remote origin..." -ForegroundColor Yellow
    git remote add origin $repoUrl
    Write-Host "✓ Remote added" -ForegroundColor Green
} else {
    Write-Host "Updating remote URL..." -ForegroundColor Yellow
    git remote set-url origin $repoUrl
    Write-Host "✓ Remote URL updated" -ForegroundColor Green
}

# Add all files
Write-Host ""
Write-Host "Adding files..." -ForegroundColor Yellow
git add .
Write-Host "✓ Files staged" -ForegroundColor Green

# Commit
Write-Host ""
Write-Host "Creating commit..." -ForegroundColor Yellow
$commitMessage = "Update project files"
git commit -m $commitMessage
if ($LASTEXITCODE -eq 0) {
    Write-Host "✓ Commit created" -ForegroundColor Green
} else {
    Write-Host "⚠ No changes to commit (or commit failed)" -ForegroundColor Yellow
}

# Push to GitHub
Write-Host ""
Write-Host "Pushing to GitHub..." -ForegroundColor Yellow
Write-Host "Repository: $repoUrl" -ForegroundColor Cyan
Write-Host "Branch: $branch" -ForegroundColor Cyan
Write-Host ""

# Try to push, if fails, set upstream
git push -u origin $branch
if ($LASTEXITCODE -ne 0) {
    Write-Host ""
    Write-Host "⚠ Push failed. Trying to set upstream..." -ForegroundColor Yellow
    git push --set-upstream origin $branch --force
}

if ($LASTEXITCODE -eq 0) {
    Write-Host ""
    Write-Host "✓✓✓ Successfully uploaded to GitHub! ✓✓✓" -ForegroundColor Green
    Write-Host "View your repo at: $repoUrl" -ForegroundColor Cyan
} else {
    Write-Host ""
    Write-Host "✗ Push failed. Please check:" -ForegroundColor Red
    Write-Host "  1. GitHub credentials are configured" -ForegroundColor Yellow
    Write-Host "  2. Repository exists and you have write access" -ForegroundColor Yellow
    Write-Host "  3. Network connection is working" -ForegroundColor Yellow
}

Write-Host ""

