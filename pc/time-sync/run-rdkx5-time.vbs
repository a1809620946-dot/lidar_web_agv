Option Explicit

Dim shell, fileSystem, scriptDirectory, powershell, command

Set shell = CreateObject("WScript.Shell")
Set fileSystem = CreateObject("Scripting.FileSystemObject")
scriptDirectory = fileSystem.GetParentFolderName(WScript.ScriptFullName)
powershell = shell.ExpandEnvironmentStrings("%SystemRoot%") & _
    "\System32\WindowsPowerShell\v1.0\powershell.exe"
command = Chr(34) & powershell & Chr(34) & _
    " -NoLogo -NoProfile -NonInteractive -WindowStyle Hidden -ExecutionPolicy Bypass -File " & _
    Chr(34) & scriptDirectory & "\sync-rdkx5-time.ps1" & Chr(34)

' Window style 0 keeps PowerShell and its children out of the interactive desktop.
shell.Run command, 0, True
