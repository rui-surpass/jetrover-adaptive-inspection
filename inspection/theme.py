"""Neutral engineering workspace with restrained orange highlights."""
from tkinter import ttk

def apply_theme(root):
    root.configure(background='#ffffff')
    style=ttk.Style(root);style.theme_use('clam')
    style.configure('.',font=('Microsoft YaHei',11),background='#ffffff',foreground='#252525')
    style.configure('TFrame',background='#ffffff')
    style.configure('TLabel',background='#ffffff',foreground='#252525')
    style.configure('TButton',background='#f4f4f4',foreground='#252525',padding=(10,7),borderwidth=1,relief='flat')
    style.map('TButton',background=[('active','#e8e8e8'),('disabled','#f5f5f5')],foreground=[('disabled','#999999')])
    style.configure('Accent.TButton',background='#333333',foreground='white',padding=(12,10))
    style.map('Accent.TButton',background=[('active','#444444')],foreground=[('disabled','#aaaaaa')])
    style.configure('Header.TFrame',background='#ffffff')
    style.configure('Header.TLabel',background='#ffffff',foreground='#252525')
    style.configure('Treeview',background='white',fieldbackground='white',foreground='#252525',rowheight=29,borderwidth=0)
    style.configure('Treeview.Heading',background='#eeeeee',foreground='#252525',font=('Microsoft YaHei',10,'bold'),padding=7)
    style.map('Treeview',background=[('selected','#ffe5c2')],foreground=[('selected','#252525')])
    style.configure('TEntry',fieldbackground='#ffffff',padding=5)
    style.configure('TCombobox',fieldbackground='#ffffff',padding=5)
    style.configure('TRadiobutton',background='white',foreground='#252525')
    style.configure('TCheckbutton',background='white',foreground='#252525')
    style.configure('Stop.TButton',background='#b63830',foreground='white')
    style.map('Stop.TButton',background=[('active','#942a24')])
    return style
