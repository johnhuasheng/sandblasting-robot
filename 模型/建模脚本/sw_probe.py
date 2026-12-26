import win32com.client
sw = win32com.client.Dispatch("SldWorks.Application")
print("revision", sw.RevisionNumber)
print("part template:", sw.GetUserPreferenceStringValue(8))
print("asm template:", sw.GetUserPreferenceStringValue(9))
print("drw template:", sw.GetUserPreferenceStringValue(10))
