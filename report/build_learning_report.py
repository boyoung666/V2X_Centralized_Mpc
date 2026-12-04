"""生成个人学习 PDF，并用同一内容更新原 Markdown；不启动任何仿真。"""
from pathlib import Path
import csv
import html
import json
import re
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Rectangle, FancyBboxPatch
import numpy as np
from reportlab.lib import colors
from reportlab.lib.enums import TA_LEFT
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, Table, TableStyle, Image, PageBreak

from learning_report_content import PAGES

ROOT = Path(__file__).resolve().parents[1]
REPORT = ROOT / "report"
FIGS = REPORT / "figures"
OUT = ROOT / "output" / "pdf"
FIGS.mkdir(exist_ok=True)
OUT.mkdir(parents=True, exist_ok=True)
FONT = "C:/Windows/Fonts/msyh.ttc"
BOLD = "C:/Windows/Fonts/msyhbd.ttc"
font_manager.fontManager.addfont(FONT)
plt.rcParams.update({
    "font.family": font_manager.FontProperties(fname=FONT).get_name(),
    "axes.unicode_minus": False, "font.size": 10, "axes.spines.top": False,
    "axes.spines.right": False, "axes.labelcolor": "#334155",
    "text.color": "#17324D", "axes.edgecolor": "#B5C4D3",
    "xtick.color": "#52657A", "ytick.color": "#52657A",
    "savefig.facecolor": "white",
})
NAVY, BLUE, TEAL, ORANGE = "#17324D", "#2776B8", "#168B85", "#D68B27"
BLUE_PALE, TEAL_PALE = "#EAF3FC", "#E8F5F2"

def save(fig, name):
    path = FIGS / f"learning_{name}.png"
    fig.savefig(path, dpi=220, bbox_inches="tight", pad_inches=.14)
    plt.close(fig)
    return path

def box(ax, x, y, w, hh, text, face=BLUE_PALE, size=11):
    ax.add_patch(FancyBboxPatch((x,y),w,hh,boxstyle="round,pad=0.03,rounding_size=.08",
                               facecolor=face, edgecolor="#A7C6DF", linewidth=1))
    ax.text(x+w/2,y+hh/2,text,ha="center",va="center",fontsize=size,linespacing=1.6)

def arrow(ax, a, b, text=None):
    ax.annotate("",xy=b,xytext=a,arrowprops=dict(arrowstyle="-|>",color=BLUE,lw=1.6))
    if text:
        ax.text((a[0]+b[0])/2,(a[1]+b[1])/2+.10,text,ha="center",fontsize=10)

def diagrams():
    fig, ax=plt.subplots(figsize=(10,4.0))
    ax.set(xlim=(0,10),ylim=(0,4)); ax.axis("off")
    ax.add_patch(Rectangle((.2,1.55),9.5,1.15,color="#E3EBF2"))
    for y in (1.93,2.31): ax.plot([.25,9.65],[y,y],"--",color="#899EB2",lw=1)
    arrow(ax,(.5,2.9),(9.4,2.9),"主线方向 · 普通段三车道")
    for x, label in [(3.5,"匝道 1 · 约 800 m"),(6.9,"匝道 2 · 约 1400 m")]:
        ax.plot([x-1,x-.6,x],[.35,.7,1.55],color="#B2C9DC",lw=16,solid_capstyle="butt")
        ax.text(x-.8,.05,label,ha="center",fontsize=10)
        ax.plot(x-.36,1.02,"o",color=ORANGE,ms=10)
        ax.text(x-.09,.95,"信号灯",fontsize=9,color="#8E5C15")
        ax.add_patch(Rectangle((x,1.15),1.1,.38,facecolor="#E3EBF2"))
    for x,label in [(2.1,"VSL 1"),(5.4,"VSL 2")]:
        ax.add_patch(FancyBboxPatch((x-.45,3.15),.9,.55,boxstyle="round,pad=.03",facecolor=TEAL))
        ax.text(x,3.42,label,color="white",ha="center",va="center",fontsize=11)
    for x,y,c in [(.9,1.73,BLUE),(1.8,2.1,"#98A7B5"),(4.1,2.49,BLUE),(5.3,1.73,"#98A7B5"),(8.2,2.1,BLUE)]:
        ax.add_patch(FancyBboxPatch((x,y-.07),.38,.15,boxstyle="round,pad=.02",facecolor=c,edgecolor="none"))
    ax.text(9.7,3.48,"蓝色：CAV\n灰色：HDV",ha="right",va="center",fontsize=9)
    save(fig,"road")

    fig,ax=plt.subplots(figsize=(10,3.9));ax.set(xlim=(0,10),ylim=(0,4));ax.axis("off")
    box(ax,.2,1.2,2.5,1.6,"SUMO 仿真\n逐辆跟驰、换道\n实验中的“路和车”",size=12)
    box(ax,6.8,1.2,2.9,1.6,"Python 控制器\nCTM 预测 + 比较动作\n计算下一次决定",face=TEAL_PALE,size=12)
    arrow(ax,(2.8,2.55),(6.65,2.55),"通过 TraCI 读取现场")
    arrow(ax,(6.65,1.45),(2.8,1.45),"通过 TraCI 执行限速与灯色")
    ax.text(5,.45,"SUMO 的结果反过来成为下一次控制的输入",ha="center",fontsize=12)
    save(fig,"worlds")

    fig,ax=plt.subplots(figsize=(10,3.8));ax.set(xlim=(0,10),ylim=(0,4));ax.axis("off")
    xs=[.25,3.65,7.05]
    for x,label in zip(xs,["1 读现场\n密度、车数、占有率","2 建立当前状态\n估计来车与模型参数","3 试候选动作\n预演未来 300 秒"]):
        box(ax,x,2.3,2.6,1.1,label,size=11)
    for x,label in zip(xs,["6 下一秒重来\n新观测修正旧预测","5 执行一秒\n下发限速和灯色","4 比较代价\n选当前可行候选中的较小者"]):
        box(ax,x,.5,2.6,1.1,label,face=TEAL_PALE,size=10.5)
    arrow(ax,(2.95,2.85),(3.5,2.85));arrow(ax,(6.35,2.85),(6.9,2.85))
    arrow(ax,(8.35,2.2),(8.35,1.7))
    arrow(ax,(6.95,1.05),(6.4,1.05));arrow(ax,(3.55,1.05),(3,1.05))
    arrow(ax,(1.55,1.7),(1.55,2.2))
    save(fig,"loop")

    fig,ax=plt.subplots(figsize=(10,4.1))
    starts=[500,501,502]
    for i,t in enumerate(starts):
        y=2-i
        ax.add_patch(Rectangle((t,y-.22),300,.44,facecolor=BLUE_PALE,edgecolor=BLUE,lw=1))
        for step in range(1,60):ax.plot([t+5*step]*2,[y-.22,y+.22],color="#9CBEDD",lw=.45)
        ax.add_patch(Rectangle((t,y-.22),1,.44,facecolor=ORANGE))
        ax.text(t+307,y,f"到 {t+300} 秒",va="center",fontsize=9)
    ax.set(xlim=(485,860),ylim=(-.55,2.75),yticks=[2,1,0],
           yticklabels=["在第 500 秒求解","在第 501 秒求解","在第 502 秒求解"],
           xticks=[500,550,600,650,700,750,800],xlabel="整个实验的时间 / 秒")
    ax.text(650,2.5,"一次窗口 = 60 个预测步，每步 5 秒",ha="center",fontsize=11)
    ax.text(650,-.5,"橙色起点：只先执行接下来 1 秒；蓝色：内部预演",ha="center",fontsize=10)
    ax.spines["left"].set_visible(False);ax.tick_params(axis="y",length=0)
    fig.tight_layout();save(fig,"horizon")

    fig,ax=plt.subplots(figsize=(10,3.2));ax.set(xlim=(0,10),ylim=(0,3.2));ax.axis("off")
    xs=[.15,2.15,4.15,6.15,8.15]
    for x,label in zip(xs,["S1\n上游段","M1\n合流 1","S2\n中间段","M2\n合流 2","S3\n下游段"]):
        box(ax,x,1.8,1.5,.95,label,face=TEAL_PALE if label.startswith("M") else BLUE_PALE)
    for a,b in zip(xs[:-1],xs[1:]):arrow(ax,(a+1.57,2.27),(b-.07,2.27))
    for x,label in [(2.15,"匝道队列 q1"),(6.15,"匝道队列 q2")]:
        box(ax,x,.2,1.5,.8,label,face="#FFF3DF",size=10)
        arrow(ax,(x+.75,1.05),(x+.75,1.72))
    save(fig,"cells")

def real_charts():
    batch=ROOT/"results/geometry_fix_20261129/normal/batch_20261129_220609_776243"
    paths=list(batch.glob("Group1_*/metrics.csv"))
    rows=list(csv.DictReader(paths[0].open(encoding="utf-8-sig")))
    x=np.array([float(r["time_sec"]) for r in rows])
    def series(k):return np.array([float(r[k]) for r in rows])
    fig,axes=plt.subplots(2,1,figsize=(10,3.4),sharex=True)
    axes[0].plot(x,series("vsl_1_mps")*3.6,color=BLUE,lw=2)
    axes[0].set(ylabel="限速 / km/h",ylim=(70,106),yticks=[80,90,100])
    axes[0].text(950,94,"VSL 1 = VSL 2，约 100 km/h",ha="center",fontsize=10)
    axes[1].plot(x,[1 if r["ramp1_meter"]=="G" else 0 for r in rows],color=TEAL,lw=2)
    axes[1].set(ylabel="两座匝道灯",ylim=(-.15,1.25),yticks=[0,1],yticklabels=["r 红灯","G 绿灯"],xlabel="仿真时间 / 秒")
    axes[1].text(950,.55,"两座灯始终为 G",ha="center",fontsize=10)
    for ax in axes:ax.grid(axis="y",alpha=.18);ax.set_xlim(0,1878.3)
    fig.tight_layout();save(fig,"actions")
    fig,axes=plt.subplots(2,1,figsize=(10,6),sharex=True)
    for cell,label,color in [("main_merge1","合流 1",BLUE),("main_merge2","合流 2",TEAL)]:
        speed=np.where(series(cell+"_vehicle_count")>0,series(cell+"_speed")*3.6,np.nan)
        axes[0].plot(x,speed,label=label,color=color,lw=1.25)
    axes[0].set(ylabel="路段平均速度 / km/h",ylim=(0,110));axes[0].legend(ncol=2,loc="lower left",frameon=False)
    axes[1].plot(x,series("active_vehs"),label="在网车辆",color=BLUE,lw=1.5)
    axes[1].plot(x,series("entry_waiting_vehs"),label="入口等待",color=ORANGE,lw=1.5)
    axes[1].set(ylabel="车辆数 / 辆",xlabel="仿真时间 / 秒");axes[1].legend(ncol=2,frameon=False,loc="upper right")
    for ax in axes:
        ax.axvspan(900,1200,color="#F6DDB5",alpha=.4,zorder=0)
        ax.axvline(1800,color="#9EA8B1",ls="--",lw=.9);ax.grid(axis="y",alpha=.18);ax.set_xlim(0,1878.3)
    fig.tight_layout();save(fig,"traffic")

pdfmetrics.registerFont(TTFont("ReportCJK",FONT,subfontIndex=0))
pdfmetrics.registerFont(TTFont("ReportCJK-Bold",BOLD,subfontIndex=0))
pdfmetrics.registerFontFamily("ReportCJK",normal="ReportCJK",bold="ReportCJK-Bold")
styles={
    "body":ParagraphStyle("body",fontName="ReportCJK",fontSize=10.2,leading=17.2,
                          textColor=colors.HexColor("#263B50"),wordWrap="CJK",spaceAfter=10),
    "title":ParagraphStyle("title",fontName="ReportCJK-Bold",fontSize=22,leading=30,
                           textColor=colors.HexColor(NAVY),wordWrap="CJK",spaceAfter=9),
    "sub":ParagraphStyle("sub",fontName="ReportCJK",fontSize=9.3,leading=14,
                         textColor=colors.HexColor("#63768A"),wordWrap="CJK",spaceAfter=19),
    "h":ParagraphStyle("h",fontName="ReportCJK-Bold",fontSize=12,leading=18,
                       textColor=colors.HexColor(BLUE),wordWrap="CJK",spaceBefore=8,spaceAfter=8),
    "cell":ParagraphStyle("cell",fontName="ReportCJK",fontSize=9,leading=14,
                          textColor=colors.HexColor("#263B50"),wordWrap="CJK"),
    "th":ParagraphStyle("th",fontName="ReportCJK-Bold",fontSize=9,leading=14,
                        textColor=colors.white,wordWrap="CJK"),
    "note":ParagraphStyle("note",fontName="ReportCJK",fontSize=9.7,leading=16.4,
                          textColor=colors.HexColor("#22516F"),wordWrap="CJK"),
    "caption":ParagraphStyle("caption",fontName="ReportCJK",fontSize=8.3,leading=12.5,
                             textColor=colors.HexColor("#63768A"),wordWrap="CJK",spaceAfter=10)
}
WIDTH=A4[0]-90

def para(text,kind="body"):
    return Paragraph(html.escape(text).replace("\n","<br/>"),styles[kind])

def page_chrome(canvas,doc):
    canvas.saveState()
    canvas.setFont("ReportCJK",8)
    canvas.setFillColor(colors.HexColor("#63768A"))
    canvas.drawString(45,A4[1]-27,"第一组 / 从零读懂我们的 MPC")
    canvas.drawRightString(A4[0]-45,A4[1]-27,"个人学习说明 · 2026-11-29")
    canvas.setStrokeColor(colors.HexColor("#DAE5EF"))
    canvas.line(45,A4[1]-35,A4[0]-45,A4[1]-35)
    canvas.drawString(45,23,"修复版单条件对照已完成；其余实验按要求暂停")
    canvas.drawRightString(A4[0]-45,23,f"{doc.page}")
    canvas.restoreState()

class LearningDoc(SimpleDocTemplate):
    def afterFlowable(self, flowable):
        if isinstance(flowable, Paragraph) and flowable.style.name == "title":
            self.section_count = getattr(self, "section_count", 0) + 1
            key = f"section_{self.section_count}"
            self.canv.bookmarkPage(key)
            self.canv.addOutlineEntry(flowable.getPlainText(), key, 0, closed=False)

def build():
    diagrams();real_charts()
    story=[]
    md=["# 车路协同控制第一组：从零读懂我们的 MPC\n",
        "个人学习说明，2026-11-29。实验已暂停。本文件与图文 PDF 使用同一份内容生成。\n",
        "图文 PDF：output/pdf/大作业报告_第1组_个人学习图解.pdf\n"]
    for index,page in enumerate(PAGES):
        if index:story.append(PageBreak())
        story.extend([para(page["title"],"title"),para(page["subtitle"],"sub")])
        md.extend([f'\n## {page["title"]}\n',page["subtitle"]+"\n"])
        for block in page["blocks"]:
            kind=block[0]
            if kind=="p":
                story.append(para(block[1]));md.append(block[1]+"\n")
            elif kind=="h":
                story.append(para(block[1],"h"));md.append("### "+block[1]+"\n")
            elif kind=="note":
                text=Paragraph("<b>"+html.escape(block[1])+"</b><br/>"+html.escape(block[2]),styles["note"])
                t=Table([[text]],colWidths=[WIDTH])
                t.setStyle(TableStyle([("BACKGROUND",(0,0),(-1,-1),colors.HexColor("#EDF5FB")),
                                      ("LINEBEFORE",(0,0),(0,-1),3,colors.HexColor(BLUE)),
                                      ("LEFTPADDING",(0,0),(-1,-1),12),("RIGHTPADDING",(0,0),(-1,-1),12),
                                      ("TOPPADDING",(0,0),(-1,-1),9),("BOTTOMPADDING",(0,0),(-1,-1),10)]))
                story.extend([t,Spacer(1,12)])
                md.append("> **"+block[1]+"**："+block[2]+"\n")
            elif kind=="table":
                headers,rows,ratios=block[1:]
                ratios=ratios or [1]*len(headers)
                widths=[WIDTH*r/sum(ratios) for r in ratios]
                data=[[para(x,"th") for x in headers]]+[[para(x,"cell") for x in row] for row in rows]
                t=Table(data,colWidths=widths,hAlign="LEFT",repeatRows=1)
                rules=[("BACKGROUND",(0,0),(-1,0),colors.HexColor(NAVY)),
                       ("VALIGN",(0,0),(-1,-1),"TOP"),("LEFTPADDING",(0,0),(-1,-1),8),
                       ("RIGHTPADDING",(0,0),(-1,-1),8),("TOPPADDING",(0,0),(-1,-1),7),
                       ("BOTTOMPADDING",(0,0),(-1,-1),7),
                       ("LINEBELOW",(0,0),(-1,0),.6,colors.HexColor(NAVY))]
                for row_index in range(1,len(data)):
                    if row_index%2:rules.append(("BACKGROUND",(0,row_index),(-1,row_index),colors.HexColor("#F2F6F9")))
                    rules.append(("LINEBELOW",(0,row_index),(-1,row_index),.3,colors.HexColor("#DDE6EE")))
                t.setStyle(TableStyle(rules));story.extend([t,Spacer(1,12)])
                md.extend(["| "+" | ".join(headers)+" |","| "+" | ".join(["---"]*len(headers))+" |"])
                md.extend("| "+" | ".join(row)+" |" for row in rows);md.append("")
            elif kind=="fig":
                from PIL import Image as PILImage
                path=FIGS/f"learning_{block[1]}.png"
                with PILImage.open(path) as im:w,hh=im.size
                scale=min(WIDTH/w,block[2]/hh)
                story.append(Image(str(path),width=w*scale,height=hh*scale))
                story.extend([Spacer(1,5),para(block[3],"caption")])
                md.append(f"![{block[3]}](figures/learning_{block[1]}.png)\n")
    target=OUT/"大作业报告_第1组_个人学习图解.pdf"
    doc=LearningDoc(str(target),pagesize=A4,rightMargin=45,leftMargin=45,
                          topMargin=51,bottomMargin=43,
                          title="从零读懂我们的 MPC - 第一组个人学习说明",
                          author="第一组个人学习记录")
    doc.build(story,onFirstPage=page_chrome,onLaterPages=page_chrome)
    (REPORT/"大作业报告_第1组.md").write_text("\n".join(md),encoding="utf-8")
    print(target)
    print("Planned pages:",len(PAGES))

if __name__=="__main__": build()
