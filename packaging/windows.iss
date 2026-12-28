; Programma di installazione per Windows (Inno Setup 6). Solo per l'utente: niente richiesta di amministratore.
; Uso: iscc /DVersion=0.3.0 /DSource=<cartella con ToolMotion.exe> /DOut=<cartella di uscita> packaging\windows.iss
; I dati dell'utente (%APPDATA%\ToolMotion) non si toccano, nemmeno disinstallando.

[Setup]
; Non cambiare: è come Windows riconosce l'app negli aggiornamenti.
AppId={{8E0C3B52-6C0E-4C0B-9D6B-5B7C1C7E2A41}
AppName=ToolMotion
AppVersion={#Version}
AppVerName=ToolMotion {#Version}
AppPublisher=ToolMotion
DefaultDirName={autopf}\ToolMotion
DefaultGroupName=ToolMotion
DisableProgramGroupPage=yes
PrivilegesRequired=lowest
PrivilegesRequiredOverridesAllowed=dialog
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
MinVersion=10.0
LicenseFile={#Source}\LICENSE
SetupIconFile={#SourcePath}\..\assets\icon.ico
UninstallDisplayIcon={app}\ToolMotion.exe
WizardStyle=modern
Compression=lzma2
SolidCompression=yes
OutputDir={#Out}
OutputBaseFilename=ToolMotion-{#Version}-windows-x64-setup

[Languages]
Name: "en"; MessagesFile: "compiler:Default.isl"
Name: "it"; MessagesFile: "compiler:Languages\Italian.isl"
Name: "de"; MessagesFile: "compiler:Languages\German.isl"
Name: "fr"; MessagesFile: "compiler:Languages\French.isl"
Name: "es"; MessagesFile: "compiler:Languages\Spanish.isl"
Name: "pt"; MessagesFile: "compiler:Languages\BrazilianPortuguese.isl"

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"

[InstallDelete]
; Le macchine di una versione prima che questa non ha più.
Type: filesandordirs; Name: "{app}\macchine"

[Files]
Source: "{#Source}\*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs

[Icons]
Name: "{autoprograms}\ToolMotion"; Filename: "{app}\ToolMotion.exe"
Name: "{autodesktop}\ToolMotion"; Filename: "{app}\ToolMotion.exe"; Tasks: desktopicon

[Run]
Filename: "{app}\ToolMotion.exe"; Description: "{cm:LaunchProgram,ToolMotion}"; Flags: nowait postinstall skipifsilent
