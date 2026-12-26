import win32com.client, pythoncom
from win32com.client import gencache
sw = gencache.EnsureDispatch("SldWorks.Application")
print(type(sw))
print("rev", sw.RevisionNumber())
doc = sw.NewDocument(sw.GetUserPreferenceStringValue(8), 0, 0, 0)
print("doc", type(doc), doc.GetTitle())
