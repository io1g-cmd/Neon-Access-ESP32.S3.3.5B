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
    echo [WARN] No changes to commit or commit failed
    echo Checking if we have any commits...
    git rev-parse --verify HEAD >nul 2>&1
    if errorlevel 1 (
        echo [ERROR] No commits found! Creating initial commit...
        git commit -m "Initial commit" --allow-empty
        if errorlevel 1 (
            echo [ERROR] Failed to create commit. Exiting.
            pause
            exit /b 1
        )
    )
)

REM Check current branch name
for /f "tokens=*" %%i in ('git branch --show-current 2^>nul') do set CURRENT_BRANCH=%%i
if "%CURRENT_BRANCH%"=="" (
    echo No branch found, creating main branch...
    git checkout -b main
    set CURRENT_BRANCH=main
) else (
    echo Current branch: %CURRENT_BRANCH%
    if not "%CURRENT_BRANCH%"=="main" (
        echo Renaming branch to main...
        git branch -M main
        set CURRENT_BRANCH=main
    )
)

REM Push to GitHub
echo.
echo Pushing to GitHub...
echo Repository: https://github.com/io1g-cmd/Neon-Access-ESP32.S3.3.5B.git
echo Branch: %CURRENT_BRANCH%
echo.

git push -u origin %CURRENT_BRANCH%
if errorlevel 1 (
    echo.
    echo [WARN] Push failed. Trying with force...
    git push --set-upstream origin %CURRENT_BRANCH% --force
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

