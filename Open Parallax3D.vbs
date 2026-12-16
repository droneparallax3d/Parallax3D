' Launch Parallax3D via shortcut when available (better taskbar icon)
Set fso = CreateObject("Scripting.FileSystemObject")
Set sh = CreateObject("WScript.Shell")
root = fso.GetParentFolderName(WScript.ScriptFullName)
sh.CurrentDirectory = root
lnk = root & "\Parallax3D.lnk"
bat = root & "\Parallax3D.bat"
If fso.FileExists(lnk) Then
  sh.Run """" & lnk & """", 1, False
Else
  sh.Run "cmd /c """ & bat & """", 1, False
End If
