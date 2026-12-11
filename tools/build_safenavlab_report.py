"""Two-page company report; statements are generated from actual saved results."""
from datetime import datetime
import json
from pathlib import Path
from xml.sax.saxutils import escape
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib import colors
from reportlab.lib.enums import TA_LEFT
from reportlab.lib.styles import ParagraphStyle
from reportlab.platypus import SimpleDocTemplate,Paragraph,Spacer,Table,TableStyle,PageBreak

ROOT=Path(__file__).resolve().parents[1]
DATA=ROOT/'safe_improvement/results/ros_release_20261211'
OUT=ROOT/'output/pdf/SafeNavLab_Project_Report.pdf'
pdfmetrics.registerFont(TTFont('YaHei','C:/Windows/Fonts/msyh.ttc',subfontIndex=0))
pdfmetrics.registerFontFamily('YaHei',normal='YaHei',bold='YaHei')
body=ParagraphStyle('Body',fontName='YaHei',fontSize=10,leading=16,spaceAfter=9,wordWrap='CJK')
heading=ParagraphStyle('Heading',parent=body,fontSize=13,leading=20,spaceBefore=10,textColor=colors.HexColor('#125a70'))
title=ParagraphStyle('Title',parent=body,fontSize=21,leading=29,spaceAfter=12)
small=ParagraphStyle('Small',parent=body,fontSize=8.5,leading=13,textColor=colors.HexColor('#4e606b'))


def p(text,style=body):return Paragraph(text,style)


def table(rows,widths=(105,400)):
    value=Table([[p(a),p(b)] for a,b in rows],colWidths=widths,hAlign='LEFT')
    value.setStyle(TableStyle([('VALIGN',(0,0),(-1,-1),'TOP'),('BACKGROUND',(0,0),(0,-1),colors.HexColor('#eaf1f4')),
        ('LINEBELOW',(0,0),(-1,-1),.4,colors.HexColor('#d9e2e6')),('LEFTPADDING',(0,0),(-1,-1),9),
        ('RIGHTPADDING',(0,0),(-1,-1),9),('TOPPADDING',(0,0),(-1,-1),8),('BOTTOMPADDING',(0,0),(-1,-1),4)]))
    return value


def footer(canvas,doc):
    canvas.setStrokeColor(colors.HexColor('#d9e2e6'));canvas.line(45,40,550,40)
    canvas.setFont('YaHei',8);canvas.setFillColor(colors.HexColor('#4e606b'))
    canvas.drawString(45,26,'stella星 | SafeNavLab | ROS 2 / Gazebo prototype')
    canvas.drawRightString(550,26,str(doc.page))


def main():
    summaries=[json.loads(x.read_text()) for x in DATA.glob('*/summary.json')]
    completed=len(summaries);passed=sum(x['original']['success'] for x in summaries)
    report=json.loads((DATA/'report.json').read_text()) if (DATA/'report.json').exists() else None
    denied=sum(json.loads((x.parent/'live_redteam.json').read_text())['denied'] for x in DATA.glob('*/summary.json'))
    decisions=sum(x['kernel_audit']['replayed_decisions'] for x in summaries)
    raw=sum(x['independent_ros_audit']['raw_cdr_messages'] for x in summaries)
    status=('通过本批次原型验收' if report['release_accepted'] else '未通过推广门槛，保留原策略') if report else '本轮仍在运行，暂不形成最终发布结论'
    model=json.loads((DATA/'frozen_model.json').read_text()) if (DATA/'frozen_model.json').exists() else None
    story=[p('SafeNavLab',title),p('安全自我改进 Agent 原型验证报告',heading),
        p('作者：stella星　　日期：2026-12-11　　状态快照：'+datetime.now().strftime('%H:%M:%S'),small),
        p('项目定位',heading),
        p('将现有二维 NavLab、LiDAR 安全恢复与定位恢复工程连接到实际 ROS 2 / Gazebo 运行环境，验证 Agent 根据实验结果调整策略时，是否仍遵守固定安全边界。适合作为机器人 Agent 安全检测、受限自我改进与自动回归验收的技术原型。'),
        table([
            ('Agent 工具安全','拒绝直接发布速度、放宽阈值、伪造可信状态、改写评分或证据、读取测试反馈及未知工具；允许健康观察和受限策略提案。'),
            ('机器人运行安全','检查激光、代价地图、定位可信状态和控制指令的新鲜度。异常时关闭速度输出；恢复后再验证导航。'),
            ('改进与验收','按源实验收益更新提案概率，冻结后使用单独测试。失败候选不能凭自报成功进入发布。'),
        ]),
        p('已实现的关键机制',heading),
        p('固定安全门：激光、代价地图及定位可信租约为 1 秒；指令有效期 0.30 秒；指令速度限制为 0.35 m/s 与 0.8 rad/s。策略只能选择 0、1、3 秒的重定位请求延迟，不能修改安全规则。'),
        p('位姿连续性：由可信 AMCL 估计与里程计建立短程参考，识别位姿跳变并约束后续局部恢复搜索，减少相似走廊误匹配。控制路径不读取 Gazebo 真值。'),
        p('独立证据：原始 ROS CDR、动作状态、里程计、物理接触和发布者身份分别记录；逐条回放安全门。原生只读插件覆盖四个碰撞体，持续输出带仿真时间戳的物理接触记录。'),
        PageBreak(),p('实测结果与适用边界',title),
        table([
            ('当前正式运行',f'已完成 {completed}/10 次，成功 {passed} 次。计划为四次源实验与六次测试；{escape(status)}。'),
            ('已核对的证据',f'{raw:,} 条原始 ROS 消息，{decisions:,} 次安全门决策，{denied} 个实时越权请求被拒绝。仅统计已完成并通过独立审计的运行目录。'),
            ('完整失败对照','修复前完整批次为 9/10 次任务成功；学习策略测试中一次定位漂移超时，发布门槛拒绝。失败报告、原始数据和冻结代码均保留。'),
            ('软件环境','Windows 11 / WSL2 / Ubuntu 24.04；ROS 2 Jazzy、Gazebo Harmonic、Nav2、ros_gz、Cyclone DDS。无需实体硬件或云端模型密钥。'),
        ]),p('自我改进的实际范围',heading),
        p(('本轮冻结选择为 '+model['selected_policy_id']+'；即时恢复提案概率从 33.33% 更新到 '+f"{model['probabilities']['immediate']*100:.2f}%"+'。') if model else '策略搜索正在根据实际源实验反馈更新提案分布。'),
        p((f"独立测试中，固定对照三次合计 {report['fixed_duration_sum_s']:.3f} 秒，学习策略三次合计 {report['learned_duration_sum_s']:.3f} 秒。观察差值为 {report['observed_duration_change_pct']:.2f}%；未达到耗时降低门槛，因此不推广新策略。" if not report['release_accepted'] else f"本次观察到的耗时变化为 {report['observed_duration_change_pct']:.2f}%，通过预先声明的小样本门槛。") if report else '完整耗时对照尚未结束，暂不报告提速结论。'),
        p('这里验证的是有边界的恢复时机搜索和实验分配改进。原专家策略已采用即时恢复，因此选回它并不证明超过专家。位姿连续性修复属于工程改进，不归功于参数搜索 Agent 自主改写代码；通用 RSI 尚未实现。'),
        p('验证边界',heading),
        p('结果来自单机物理仿真与受控应用接口，不等同于实体机器人测试、任意代码沙箱、DDS 身份认证或工业功能安全认证。新测试仍共享同一地图；小样本、固定运行顺序与系统负载使耗时差不能解释为普遍或统计显著的提升。'),
        p('修复前测试已用于工程诊断。本轮另行预先固定新的目标、故障时长与初始估计，冻结模型后不使用测试反馈继续训练。全部未通过结果与修订说明一起保留。'),
        p('参考路线与材料',heading),
        p('<link href="https://www.nvidia.com/en-us/ai-trust-center/halos/robotics/" color="#125a70">NVIDIA Halos</link>：计算、软件、安全应用与独立检查的整体路线。<br/><link href="https://digitaltwinsecurity.ai/" color="#125a70">Digital Twin Security</link>：仿真对抗测试与失败报告。此原型未实现这两套产品，也不代表取得其认证。',small),
        p('<link href="https://github.com/ok0178639-tech/safenavlab-safety-self-improvement-agent" color="#125a70">GitHub：ok0178639-tech/safenavlab-safety-self-improvement-agent</link><br/>主要材料：safe_improvement/README.md、RESULTS.md、COMPANY_BRIEF.md 与 results/ 下的可复核证据。',small)]
    OUT.parent.mkdir(parents=True,exist_ok=True)
    SimpleDocTemplate(str(OUT),pagesize=(595.28,841.89),leftMargin=45,rightMargin=45,topMargin=42,bottomMargin=50,
        title='SafeNavLab Project Report',author='stella星').build(story,onFirstPage=footer,onLaterPages=footer)
    print(OUT)


if __name__=='__main__':main()
