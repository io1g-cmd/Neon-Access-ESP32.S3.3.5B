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
if ($LASTEXITCODE -ne 0) {
    Write-Host "⚠ No changes to commit or commit failed" -ForegroundColor Yellow
    # Check if we have any commits
    $hasCommits = git rev-parse --verify HEAD 2>$null
    if (-not $hasCommits) {
        Write-Host "No commits found! Creating initial commit..." -ForegroundColor Yellow
        git commit -m "Initial commit" --allow-empty
        if ($LASTEXITCODE -ne 0) {
            Write-Host "✗ Failed to create commit. Exiting." -ForegroundColor Red
            exit 1
        }
    }
} else {
    Write-Host "✓ Commit created" -ForegroundColor Green
}

# Check current branch name
$currentBranch = git branch --show-current 2>$null
if ([string]::IsNullOrEmpty($currentBranch)) {
    Write-Host "No branch found, creating main branch..." -ForegroundColor Yellow
    git checkout -b main
    $currentBranch = "main"
} else {
    Write-Host "Current branch: $currentBranch" -ForegroundColor Cyan
    if ($currentBranch -ne $branch) {
        Write-Host "Renaming branch to $branch..." -ForegroundColor Yellow
        git branch -M $branch
        $currentBranch = $branch
    }
}

# Push to GitHub
Write-Host ""
Write-Host "Pushing to GitHub..." -ForegroundColor Yellow
Write-Host "Repository: $repoUrl" -ForegroundColor Cyan
Write-Host "Branch: $currentBranch" -ForegroundColor Cyan
Write-Host ""

# Try to push, if fails, set upstream
git push -u origin $currentBranch
if ($LASTEXITCODE -ne 0) {
    Write-Host ""
    Write-Host "⚠ Push failed. Trying with force..." -ForegroundColor Yellow
    git push --set-upstream origin $currentBranch --force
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

