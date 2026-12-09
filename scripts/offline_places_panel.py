#!/usr/bin/env python3
"""Select and save named locations on a saved map without contacting a robot."""
import argparse
from pathlib import Path
import tkinter as tk
from tkinter import ttk,messagebox

from PIL import Image,ImageTk
from lab_catalog import LabCatalog
from offline_places_core import add_place,delete_place,pixel_to_pose
import session_storage as storage

ROOT=Path(__file__).resolve().parents[1]


class PlacesPanel:
    def __init__(self,root,catalog_file):
        self.root=root;self.catalog=LabCatalog(catalog_file);self.scale=1.;self.photo=None
        self.selected=None;self.ids=[]
        self.status=tk.StringVar(value='Chọn một điểm trên vùng trắng, nhập tên và bấm LƯU ĐỊA ĐIỂM.')
        self.name=tk.StringVar();self.heading=tk.StringVar(value='0')
        root.title('Đặt địa điểm — map đã lưu (ngoại tuyến)')
        root.geometry(f'{min(1200,root.winfo_screenwidth()-60)}x{min(780,root.winfo_screenheight()-60)}')
        outer=ttk.Frame(root,padding=8);outer.pack(fill='both',expand=True)
        right=ttk.Frame(outer,width=320,padding=(10,0));right.pack(side='right',fill='y')
        left=ttk.Frame(outer);left.pack(side='left',fill='both',expand=True)
        view=ttk.Frame(left);view.pack(fill='both',expand=True)
        self.canvas=tk.Canvas(view,bg='#292929',highlightthickness=0)
        hbar=ttk.Scrollbar(view,orient='horizontal',command=self.canvas.xview)
        vbar=ttk.Scrollbar(view,orient='vertical',command=self.canvas.yview)
        self.canvas.configure(xscrollcommand=hbar.set,yscrollcommand=vbar.set)
        vbar.pack(side='right',fill='y');hbar.pack(side='bottom',fill='x');self.canvas.pack(fill='both',expand=True)
        self.canvas.bind('<Button-1>',self.pick)
        tools=ttk.Frame(left);tools.pack(fill='x',pady=4)
        ttk.Button(tools,text='− Thu nhỏ',command=lambda:self.zoom(.8)).pack(side='left')
        ttk.Button(tools,text='+ Phóng to',command=lambda:self.zoom(1.25)).pack(side='left',padx=5)
        ttk.Button(tools,text='Vừa cửa sổ',command=self.fit).pack(side='left')
        ttk.Label(right,text='MAP ĐÃ LƯU: '+self.catalog.path.parent.name,font=('',13,'bold'),wraplength=300).pack(anchor='w',pady=(0,8))
        ttk.Label(right,text='Chế độ ngoại tuyến: chưa kết nối robot, không gửi lệnh di chuyển.',wraplength=300).pack(anchor='w',pady=4)
        ttk.Label(right,text='1. Bấm điểm trống trên map').pack(anchor='w',pady=(12,4))
        ttk.Label(right,text='2. Nhập tên địa điểm').pack(anchor='w')
        ttk.Entry(right,textvariable=self.name,width=30).pack(fill='x',pady=4)
        ttk.Label(right,text='Hướng khi tới nơi (độ; 0 = +X của map)').pack(anchor='w')
        ttk.Entry(right,textvariable=self.heading,width=10).pack(anchor='w',pady=4)
        ttk.Button(right,text='LƯU ĐỊA ĐIỂM',command=self.save).pack(fill='x',pady=6)
        ttk.Label(right,text='Địa điểm đã lưu (1/2/3 ngón theo thứ tự gán):',wraplength=300).pack(anchor='w',pady=(10,4))
        self.places=tk.Listbox(right,height=8,width=32);self.places.pack(fill='x')
        ttk.Button(right,text='XÓA ĐỊA ĐIỂM ĐÃ CHỌN',command=self.delete).pack(fill='x',pady=6)
        ttk.Separator(right).pack(fill='x',pady=8)
        ttk.Label(right,textvariable=self.status,wraplength=300).pack(anchor='w')
        ttk.Label(right,text='Khi nối robot: định vị bằng 2D Pose Estimate, kiểm tra LiDAR khớp tường rồi mới điều hướng.',wraplength=300).pack(anchor='w',pady=10)
        root.after(100,self.fit)

    def redraw(self):
        image=Image.fromarray(self.catalog.map.image)
        size=(max(1,round(image.width*self.scale)),max(1,round(image.height*self.scale)))
        # Ubuntu 22.04 ships Pillow 9.0, before Image.Resampling was added.
        self.photo=ImageTk.PhotoImage(image.resize(size,Image.NEAREST))
        self.canvas.delete('all');self.canvas.create_image(0,0,anchor='nw',image=self.photo)
        self.canvas.configure(scrollregion=(0,0,*size))
        self.ids=[];self.places.delete(0,'end')
        gestures=self.catalog.data.get('gesture_destinations',[])
        for region in self.catalog.regions.values():
            rid=region['id'];p=region['goal'];u,v=self.catalog.map.world_to_pixel(p['x'],p['y'])
            x=(u+.5)*self.scale;y=(v+.5)*self.scale
            self.canvas.create_oval(x-6,y-6,x+6,y+6,fill='#fa8c14',outline='black',width=2)
            self.canvas.create_text(x+9,y-10,text=region['name'],fill='#0058c9',anchor='sw',font=('',10,'bold'))
            number=str(gestures.index(rid)+1)+' ngón · ' if rid in gestures[:3] else ''
            self.ids.append(rid);self.places.insert('end',number+region['name'])
        if self.selected:
            u,v=self.selected;x=(u+.5)*self.scale;y=(v+.5)*self.scale
            self.canvas.create_oval(x-8,y-8,x+8,y+8,outline='#0072e3',width=3)
            self.canvas.create_line(x-11,y,x+11,y,fill='#0072e3',width=2)
            self.canvas.create_line(x,y-11,x,y+11,fill='#0072e3',width=2)

    def fit(self):
        w=max(1,self.canvas.winfo_width()-5);h=max(1,self.canvas.winfo_height()-5)
        self.scale=max(.1,min(w/self.catalog.map.width,h/self.catalog.map.height,3.))
        self.redraw()

    def zoom(self,factor):self.scale=max(.1,min(5.,self.scale*factor));self.redraw()

    def pick(self,event):
        u=int(self.canvas.canvasx(event.x)/self.scale);v=int(self.canvas.canvasy(event.y)/self.scale)
        try:
            x,y,_=pixel_to_pose(self.catalog,u,v,float(self.heading.get()))
            self.selected=(u,v);self.status.set(f'Đã chọn X={x:.2f} m, Y={y:.2f} m. Nhập tên rồi bấm LƯU ĐỊA ĐIỂM.')
        except ValueError as exc:self.selected=None;self.status.set('Không chọn được: '+str(exc))
        self.redraw()

    def save(self):
        try:
            if self.selected is None:raise ValueError('Hãy bấm chọn một điểm hợp lệ trên bản đồ.')
            x,y,yaw=pixel_to_pose(self.catalog,*self.selected,float(self.heading.get()))
            self.catalog=add_place(self.catalog.path,self.name.get(),x,y,yaw)
            self.status.set('Đã lưu địa điểm vào bản đồ đang mở. Có thể tiếp tục chọn điểm khác.')
            self.name.set('');self.selected=None;self.redraw()
        except (ValueError,OSError) as exc:self.status.set('Chưa lưu địa điểm: '+str(exc))

    def delete(self):
        selection=self.places.curselection()
        if not selection:self.status.set('Hãy chọn địa điểm trong danh sách trước.');return
        rid=self.ids[selection[0]];name=self.catalog.regions[rid]['name']
        if not messagebox.askyesno('Xác nhận xóa',f'Xóa địa điểm “{name}” khỏi map này?',parent=self.root):return
        try:
            self.catalog=delete_place(self.catalog.path,rid);self.status.set('Đã xóa địa điểm '+name);self.redraw()
        except (ValueError,OSError) as exc:self.status.set('Chưa xóa địa điểm: '+str(exc))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--catalog',type=Path)
    p.add_argument('--namespace',default='',help='Robot namespace used for the saved-map context')
    args=p.parse_args()
    catalog=args.catalog or storage.latest(ROOT,storage.context('robot','',args.namespace))
    if catalog is None:raise SystemExit('Chưa có map robot mặc định; chọn --catalog đường dẫn destinations.yaml.')
    root=tk.Tk();PlacesPanel(root,catalog);root.mainloop()


if __name__=='__main__':main()
