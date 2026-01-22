@echo off
REM One-click upload to GitHub script (Windows CMD version)
REM Usage: upload-to-github.cmd

echo === Neon-Access GitHub Upload Script ===
echo.

REM Check if git is installed
git --version >nul 2>&1
if errorlevel 1 (
    echo [ERROR] Git not found! Please install Git first.
    pause
    exit /b 1
)

echo [OK] Git found
echo.

REM Navigate to script directory
cd /d "%~dp0"

REM Initialize git if not already initialized
if not exist ".git" (
    echo Initializing git repository...
    git init
    git branch -M main
    echo [OK] Git repository initialized
) else (
    echo [OK] Git repository already exists
)

REM Check and set remote
git remote get-url origin >nul 2>&1
if errorlevel 1 (
    echo Adding remote origin...
    git remote add origin https://github.com/io1g-cmd/Neon-Access-ESP32.S3.3.5B.git
    echo [OK] Remote added
) else (
    echo Updating remote URL...
    git remote set-url origin https://github.com/io1g-cmd/Neon-Access-ESP32.S3.3.5B.git
    echo [OK] Remote URL updated
)

REM Add all files
echo.
echo Adding files...
git add .
echo [OK] Files staged

REM Commit
echo.
echo Creating commit...
git commit -m "Update project files"
if errorlevel 1 (
    echo [WARN] No changes to commit
) else (
    echo [OK] Commit created
)

REM Push to GitHub
echo.
echo Pushing to GitHub...
echo Repository: https://github.com/io1g-cmd/Neon-Access-ESP32.S3.3.5B.git
echo Branch: main
echo.

git push -u origin main
if errorlevel 1 (
    echo.
    echo [WARN] Push failed. Trying with force...
    git push --set-upstream origin main --force
)

if errorlevel 1 (
    echo.
    echo [ERROR] Push failed. Please check:
    echo   1. GitHub credentials are configured
    echo   2. Repository exists and you have write access
    echo   3. Network connection is working
) else (
    echo.
    echo [SUCCESS] Successfully uploaded to GitHub!
    echo View your repo at: https://github.com/io1g-cmd/Neon-Access-ESP32.S3.3.5B
)

echo.
pause

