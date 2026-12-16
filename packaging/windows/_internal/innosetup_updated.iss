; Parallax3D FULL Windows installer (.exe): the whole software (backend source, UI, Python, engines).
; Built by build_updated_installer.bat (it runs the frontend build first).
; Compile from repository root, or with paths relative to this file (packaging/windows)

#define RepoRoot "..\..\.."
#define MyAppName "Parallax3D"
#define VerFile FileOpen(RepoRoot + "\VERSION")
#define MyAppVersion FileRead(VerFile)
#expr FileClose(VerFile)
#undef VerFile
#define BuildStamp GetDateTimeString('yyyymmdd_hhnn', '', '')
#define MyAppPublisher "Parallax3D"
#define MyAppURL "https://parallax3d"

[Setup]
AppId={{443998BA-9F8F-4A69-9A96-0D8FBC8C6393}
AppName={#MyAppName}
AppVersion={#MyAppVersion}
AppVerName=Parallax3D_v{#MyAppVersion}
AppPublisher={#MyAppPublisher}
AppPublisherURL={#MyAppURL}
AppSupportURL={#MyAppURL}
AppUpdatesURL={#MyAppURL}
DefaultDirName=C:\Parallax3D
DefaultGroupName={#MyAppName}
AllowNoIcons=yes
OutputDir={#RepoRoot}\dist
OutputBaseFilename=Parallax3D_v{#MyAppVersion}
Compression=lzma
SolidCompression=yes
ArchitecturesAllowed=x64
ArchitecturesInstallIn64BitMode=x64
#ifndef SKIP_SIGN
SignTool=signtool
#endif
PrivilegesRequired=lowest
PrivilegesRequiredOverridesAllowed=commandline
UsePreviousAppDir=no
SetupIconFile={#RepoRoot}\frontend\public\logo.ico
LicenseFile={#RepoRoot}\LICENSE

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"

[Files]
Source: "{#RepoRoot}\licenses\*"; DestDir: "{app}\licenses"; Flags: ignoreversion recursesubdirs createallsubdirs
; Parallax3D's own backend ships as Python source (AGPL-3.0).
Source: "{#RepoRoot}\LICENSE"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#RepoRoot}\backend\p3d_entry.py"; DestDir: "{app}\backend"; Flags: ignoreversion
Source: "{#RepoRoot}\backend\algo\*"; DestDir: "{app}\backend\algo"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\api\*"; DestDir: "{app}\backend\api"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\brain\*"; DestDir: "{app}\backend\brain"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\coord_engine\*"; DestDir: "{app}\backend\coord_engine"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\gcp_meter\*"; DestDir: "{app}\backend\gcp_meter"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\general_engine\*"; DestDir: "{app}\backend\general_engine"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\georef_check\*"; DestDir: "{app}\backend\georef_check"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\geotag\*"; DestDir: "{app}\backend\geotag"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\gnss\*"; DestDir: "{app}\backend\gnss"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\licensing\*"; DestDir: "{app}\backend\licensing"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\mapping\*"; DestDir: "{app}\backend\mapping"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\native_engine\*"; DestDir: "{app}\backend\native_engine"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\opendm\*"; DestDir: "{app}\backend\opendm"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\pipelines\*"; DestDir: "{app}\backend\pipelines"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\planner\*"; DestDir: "{app}\backend\planner"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\stages\*"; DestDir: "{app}\backend\stages"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\update_check\*"; DestDir: "{app}\backend\update_check"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\auth_gate\*"; DestDir: "{app}\backend\auth_gate"; Excludes: "__pycache__,*.bak*,*.tmpx,*.pyc,_deploy_*,_to_delete,logs"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\data\*"; DestDir: "{app}\backend\data"; Excludes: "__pycache__,*.bak*,_deploy_*,logs"; Flags: ignoreversion recursesubdirs createallsubdirs
Source: "{#RepoRoot}\backend\templates\*"; DestDir: "{app}\backend\templates"; Excludes: "__pycache__,*.bak*,_deploy_*,logs"; Flags: ignoreversion recursesubdirs createallsubdirs
Source: "{#RepoRoot}\backend\SuperBuild\install\bin\*"; DestDir: "{app}\backend\SuperBuild\install\bin"; Excludes: "__pycache__"; Flags: ignoreversion recursesubdirs createallsubdirs
; CUDA build of COLMAP (optional, C1/C2): used for keypoints and matching when the PC has an NVIDIA GPU.
; Put the unzipped colmap-x64-windows-cuda folder at backend\SuperBuild\install\colmap_cuda before building.
Source: "{#RepoRoot}\backend\SuperBuild\install\colmap_cuda\*"; DestDir: "{app}\backend\SuperBuild\install\colmap_cuda"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\SuperBuild\install\lib\python3.12\*"; DestDir: "{app}\backend\SuperBuild\install\lib\python3.12"; Excludes: "__pycache__"; Flags: ignoreversion recursesubdirs createallsubdirs
Source: "{#RepoRoot}\backend\venv\*"; DestDir: "{app}\backend\venv"; Excludes: "__pycache__"; Flags: ignoreversion recursesubdirs createallsubdirs
Source: "{#RepoRoot}\backend\python312\*"; DestDir: "{app}\backend\venv\Scripts"; Excludes: "__pycache__"; Flags: ignoreversion recursesubdirs createallsubdirs
Source: "{#RepoRoot}\backend\configure.py"; DestDir: "{app}\backend"; Flags: ignoreversion skipifsourcedoesntexist
Source: "{#RepoRoot}\backend\console.bat"; DestDir: "{app}\backend"; Flags: ignoreversion
Source: "{#RepoRoot}\backend\run.py"; DestDir: "{app}\backend"; Flags: ignoreversion
Source: "{#RepoRoot}\backend\run.bat"; DestDir: "{app}\backend"; Flags: ignoreversion
Source: "{#RepoRoot}\backend\settings.yaml"; DestDir: "{app}\backend"; Flags: ignoreversion
Source: "{#RepoRoot}\backend\win32env.bat"; DestDir: "{app}\backend"; Flags: ignoreversion
Source: "{#RepoRoot}\backend\winrun.bat"; DestDir: "{app}\backend"; Flags: ignoreversion
Source: "{#RepoRoot}\backend\winpostinstall.bat"; DestDir: "{app}\backend"; Flags: ignoreversion
Source: "{#RepoRoot}\backend\requirements.txt"; DestDir: "{app}\backend"; Flags: ignoreversion
Source: "{#RepoRoot}\Parallax3D.bat"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#RepoRoot}\Open Parallax3D.vbs"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#RepoRoot}\VERSION"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#RepoRoot}\run.bat"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#RepoRoot}\run.py"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#RepoRoot}\frontend\public\logo.png"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#RepoRoot}\frontend\public\logo.ico"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#RepoRoot}\frontend\dist\*"; DestDir: "{app}\frontend\dist"; Flags: ignoreversion recursesubdirs createallsubdirs
Source: "{#RepoRoot}\frontend\package.json"; DestDir: "{app}\frontend"; Flags: ignoreversion
Source: "{#RepoRoot}\backend\SuperBuild\download\vc_redist.x64.exe"; DestDir: {tmp}; Flags: dontcopy

[Dirs]
Name: "{commonappdata}\Parallax3D"; Permissions: users-modify

[Icons]
Name: {group}\Parallax3D; Filename: "{app}\Parallax3D.bat"; WorkingDir: "{app}"; IconFilename: "{app}\logo.ico"
Name: {group}\Parallax3D Console; Filename: "{app}\backend\console.bat"; WorkingDir: "{app}\backend"; IconFilename: "{app}\logo.ico"
Name: "{userdesktop}\Parallax3D"; Filename: "{app}\Parallax3D.bat"; WorkingDir: "{app}"; IconFilename: "{app}\logo.ico"; Tasks: desktopicon
Name: "{userdesktop}\Parallax3D Console"; Filename: "{app}\backend\console.bat"; WorkingDir: "{app}\backend"; IconFilename: "{app}\logo.ico"; Tasks: desktopicon

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"; Flags: unchecked

[Run]
Filename: "{tmp}\vc_redist.x64.exe"; StatusMsg: "Installing Visual C++ Redistributable Packages for Visual Studio 2019"; Parameters: "/quiet"; Check: VC2019RedistNeedsInstall ; Flags: waituntilterminated
Filename: "{app}\backend\winpostinstall.bat"; StatusMsg: "Post Install"; Flags: waituntilterminated runhidden
Filename: "{app}\Parallax3D.bat"; Description: {cm:LaunchProgram,Parallax3D}; Flags: nowait postinstall skipifsilent

[Code]

function VC2019RedistNeedsInstall: Boolean;
var
  Version: String;
begin
  if RegQueryStringValue(HKEY_LOCAL_MACHINE,
       'SOFTWARE\Microsoft\VisualStudio\14.0\VC\Runtimes\x64', 'Version', Version) then
  begin
    Log('VC Redist Version check : found ' + Version);
    Result := (CompareStr(Version, 'v14.14.26429.03')<0);
  end
  else
  begin
    Result := True;
  end;
  if (Result) then
  begin
    ExtractTemporaryFile('vc_redist.x64.exe');
  end;
end;

function GetUninstallString(): String;
var
  sUnInstPath: String;
  sUnInstallString: String;
begin
  sUnInstPath := ExpandConstant('Software\Microsoft\Windows\CurrentVersion\Uninstall\{#emit SetupSetting("AppId")}_is1');
  sUnInstallString := '';
  if not RegQueryStringValue(HKLM, sUnInstPath, 'UninstallString', sUnInstallString) then
    RegQueryStringValue(HKCU, sUnInstPath, 'UninstallString', sUnInstallString);
  Result := sUnInstallString;
end;

function IsUpgrade(): Boolean;
begin
  Result := (GetUninstallString() <> '');
end;

function UnInstallOldVersion(): Integer;
var
  sUnInstallString: String;
  iResultCode: Integer;
begin
  Result := 0;
  sUnInstallString := GetUninstallString();
  if sUnInstallString <> '' then begin
    sUnInstallString := RemoveQuotes(sUnInstallString);
    if Exec(sUnInstallString, '/SILENT /NORESTART /SUPPRESSMSGBOXES','', SW_HIDE, ewWaitUntilTerminated, iResultCode) then
      Result := 3
    else
      Result := 2;
  end else
    Result := 1;
end;

procedure CurStepChanged(CurStep: TSetupStep);
begin
  if (CurStep=ssInstall) then
  begin
    if (IsUpgrade()) then
    begin
      UnInstallOldVersion();
    end;
  end;
end;

[UninstallDelete]
Type: filesandordirs; Name: "{app}\backend"
Type: filesandordirs; Name: "{app}\frontend"
Type: filesandordirs; Name: "{app}\contrib"
Type: filesandordirs; Name: "{app}\licenses"
