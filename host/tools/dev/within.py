"""A file's name from a folder, with forward slashes: its own where no path leads there."""
import os


def named(path, root, paths=os.path):
    """`path` from `root` where it lies in it, else whole - a temporary file's, or one on another drive of a Windows
    machine, where no relative path exists (`relpath` raises): a runner's checkout is on D: and its TEMP on C:.
    `paths`: the system's rules (`ntpath`, `posixpath`), this one's unless told."""
    path, root = paths.abspath(path), paths.abspath(root)
    try:
        inside = paths.commonpath([path, root]) == root
    except ValueError:
        inside = False
    return (paths.relpath(path, root) if inside else path).replace('\\', '/')
