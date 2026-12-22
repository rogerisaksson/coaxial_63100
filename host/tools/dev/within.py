"""A file's name from a folder, with forward slashes: its own where no path leads there."""
import os


def named(path, root, paths=os.path):
    """`path` from `root` where it lies in it, else whole - a temporary file's, or one on another drive of a Windows
    machine, where no relative path exists (`relpath` raises): a runner's checkout is on D: and its TEMP on C:.
    `paths`: the system's rules (`ntpath`, `posixpath`), this one's unless told - Windows' tell no case apart, and
    pyright prints a drive's letter small."""
    path, root = paths.abspath(path), paths.abspath(root)
    try:
        inside = paths.normcase(paths.commonpath([path, root])) == paths.normcase(root)
    except ValueError:
        inside = False
    return (paths.relpath(path, root) if inside else path).replace('\\', '/')
