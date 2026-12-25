"""Independent, read-only readiness and mapping status dialog."""
from pathlib import Path
import json
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

from readiness import checks, commissioning_context, mapping_comparison, recent, MAP_MAX_AGE
from robot_errors import SLAM_POSE_ERROR, SLAM_POSE_POLICY
from readiness_bridge import PREFIX
from rcm_state import RCMReader, MAP_STATES
from ros_telemetry import _remote_python


def request(reader):
    source=Path(__file__).with_name("readiness_bridge.py").read_text(encoding="utf-8")
    channel=reader.open_control_channel()
    try:
        channel.settimeout(4)
        channel.exec_command(_remote_python(reader.namespace,source))
        data=bytearray()
        deadline=time.monotonic()+25
        while time.monotonic()<deadline:
            if channel.recv_ready():
                data.extend(channel.recv(8192))
                if len(data)>65536:
                    raise RuntimeError("Слишком большой ответ ROS")
            if channel.recv_stderr_ready():
                channel.recv_stderr(8192)
            if channel.exit_status_ready() and not channel.recv_ready():
                break
            time.sleep(.025)
        else:
            raise RuntimeError("Тайм-аут чтения ROS")
        if channel.recv_exit_status()!=0:
            raise RuntimeError("Ошибка диагностического процесса ROS")
        rows=[s for s in data.splitlines() if s.startswith(PREFIX.encode())]
        if len(rows)!=1:
            raise RuntimeError("Не получен однозначный ответ ROS")
        result=json.loads(rows[0][len(PREFIX):])
        if not isinstance(result,dict):
            raise RuntimeError("Неверный ответ ROS")
        if result.get("error"):
            raise RuntimeError(str(result["error"])[:1000])
        if not isinstance(result.get("status"),dict) or not isinstance(result.get("graph"),dict):
            raise RuntimeError("Нет полей статуса ROS")
        return result
    finally:
        channel.close()


def value(v):
    if v is None:
        return "—"
    if type(v) is bool:
        return "да" if v else "нет"
    if isinstance(v,float):
        return f"{v:.4g}"
    return str(v)


class ReadinessDialog:
    def __init__(self,app):
        self.app=app
        self.reader=app.connected_reader()
        self.rcm=RCMReader(app.ssh_host.get())
        self.window=tk.Toplevel(app.root)
        self.window.title("KUKA | Real Mapping — диагностика")
        self.window.geometry("1080x830")
        self.window.minsize(820,680)
        self.window.transient(app.root)
        self.window.protocol("WM_DELETE_WINDOW",self.close)
        self.window.bind("<Destroy>",self.destroyed,add="+")
        self.timer=None
        self.busy=False
        self.events=queue.Queue(maxsize=1)
        self.ros_record=None
        self.graph=None
        self.error=""
        self.rows_key=None
        self.auto=tk.BooleanVar(self.window,value=False)
        self.next_query=0
        self.header=tk.StringVar(self.window)
        self.context=tk.StringVar(self.window)
        self.mapping=tk.StringVar(self.window)
        self.diagnostic=tk.StringVar(self.window)
        self.report_text=""
        ttk.Label(self.window,text="Real Mapping — диагностика готовности",font=("Segoe UI",16,"bold")).pack(anchor="w",padx=12,pady=(12,3))
        ttk.Label(self.window,text="Только наблюдение. Проверка не разрешает движение и не заменяет preflight.",
                  wraplength=950).pack(anchor="w",padx=12)
        ttk.Label(self.window,textvariable=self.header,wraplength=950).pack(anchor="w",padx=12,pady=5)
        body=ttk.Frame(self.window);body.pack(fill="both",expand=True,padx=12)
        self.table=ttk.Treeview(body,columns=("name","actual","expected","state"),show="headings",height=10)
        for key,label,width in (("name","Условие",355),("actual","Получено",130),("expected","Требуется (стенд)",160),("state","Результат",160)):
            self.table.heading(key,text=label);self.table.column(key,width=width,minwidth=60)
        self.table.tag_configure("blocked",foreground="#b63228")
        self.table.tag_configure("unknown",foreground="#946218")
        self.table.tag_configure("ok",foreground="#21674c")
        scroll=ttk.Scrollbar(body,command=self.table.yview)
        self.table.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right",fill="y");self.table.pack(side="left",fill="both",expand=True)
        ttk.Label(self.window,textvariable=self.context,wraplength=950,justify="left").pack(fill="x",padx=12,pady=5)
        ttk.Separator(self.window).pack(fill="x",padx=12)
        ttk.Label(self.window,text="Пусконаладочная телеметрия (отдельные источники)",font=("Segoe UI",12,"bold")).pack(anchor="w",padx=12,pady=(5,2))
        ttk.Label(self.window,textvariable=self.diagnostic,wraplength=1000,justify="left").pack(fill="x",padx=12,pady=4)
        ttk.Separator(self.window).pack(fill="x",padx=12)
        ttk.Label(self.window,text="Согласование штатной картографии",font=("Segoe UI",12,"bold")).pack(anchor="w",padx=12,pady=(7,2))
        ttk.Label(self.window,textvariable=self.mapping,wraplength=950,justify="left").pack(fill="x",padx=12,pady=4)
        bar=ttk.Frame(self.window);bar.pack(fill="x",padx=12,pady=(0,12))
        self.refresh_button=ttk.Button(bar,text="Обновить статус ROS",command=self.query)
        self.refresh_button.pack(side="left")
        ttk.Checkbutton(bar,text="Автоопрос ROS (8 с)",variable=self.auto).pack(side="left",padx=10)
        ttk.Button(bar,text="Копировать диагностику",command=self.copy_report).pack(side="left",padx=8)
        ttk.Button(bar,text="Закрыть",command=self.close).pack(side="right")
        self.window.grab_set()
        self.rcm.start()
        self.query()
        self.refresh()

    def copy_report(self):
        self.window.clipboard_clear()
        self.window.clipboard_append(self.report_text)

    def query(self):
        if self.busy:
            return
        if self.reader is None or self.app.connected_reader() is not self.reader:
            self.error="Подключите ROS и откройте окно заново"
            self.ros_record=self.graph=None
            self.next_query=time.monotonic()+8
            return
        self.busy=True
        self.error=""
        self.refresh_button.configure(state="disabled")
        def worker():
            try:
                reply=request(self.reader)
                item=(reply,time.monotonic(),"")
            except Exception as exc:
                item=(None,time.monotonic(),str(exc)[:1000])
            self.events.put(item)
        threading.Thread(target=worker,daemon=True,name="readiness-status").start()

    def refresh(self):
        now=time.monotonic()
        connected=self.reader is not None and self.app.connected_reader() is self.reader
        try:
            reply,at,error=self.events.get_nowait()
            self.busy=False
            self.next_query=now+8
            self.refresh_button.configure(state="normal")
            self.error=error
            self.ros_record=(reply["status"],at) if reply and connected else None
            self.graph=(reply["graph"],at) if reply and connected else None
        except queue.Empty:
            pass
        if not connected:
            self.ros_record=self.graph=None
        elif self.auto.get() and not self.busy and now>=self.next_query:
            self.query()
        ros=self.app.ros_messages if connected else {}
        rows=checks(ros,now)
        # Rebuild only when visible values change; preserve scroll position.
        key=tuple((r.field,value(r.actual),r.state) for r in rows)
        if key!=self.rows_key:
            y=self.table.yview()[0]
            self.table.delete(*self.table.get_children())
            for r in sorted(rows,key=lambda a:{"blocked":0,"unknown":1,"ok":2}[a.state]):
                self.table.insert("","end",values=(r.label+" · "+r.field,value(r.actual),value(r.expected),
                    {"blocked":"Не пройдено","unknown":"Не проверено","ok":"Совпадает"}[r.state]),tags=(r.state,))
            self.table.yview_moveto(y)
            self.rows_key=key
        blocked=sum(r.state=="blocked" for r in rows)
        unknown=sum(r.state=="unknown" for r in rows)
        self.header.set(f"Не пройдено: {blocked} · Не проверено: {unknown} · совпало: {len(rows)-blocked-unknown} "
                        "· Предварительная оценка для шасси, не итоговый допуск")
        status=recent(ros.get("status"),now,5) or {}
        app_status=recent(ros.get("app_running_status"),now,10) or {}
        app_codes=app_status.get("error_code")
        slam_note=("\n0x8201: " + SLAM_POSE_POLICY
                   if isinstance(app_codes,(list,tuple)) and any(type(c) is int and c==SLAM_POSE_ERROR for c in app_codes)
                   else "")
        graph=recent(self.graph,now,MAP_MAX_AGE)
        endpoints=("DDS /cmd_vel: издателей "+value(graph.get("publishers"))+", подписчиков "+value(graph.get("subscribers"))
                   +" (без тестового издателя; только снимок)" if graph else "DDS /cmd_vel: нет свежего снимка")
        self.context.set(f"Локализация (ROS): {value(status.get('localizer_normal'))} · "
                         f"raw_error_code: {value(status.get('raw_error_code'))} · {endpoints}\n"
                         "Заряд ≥30% и диапазон напряжения — ограничения нашего стенда. "
                         "Физические условия, подтверждение оператора и реальный DDS preflight здесь не проверяются."
                         +slam_note)
        snap=self.rcm.snapshot(now) if connected else {"report":None}
        m=(snap.get("report") or {}).get("mapping")
        r=recent(self.ros_record,now,MAP_MAX_AGE)
        ros_text=(f"ROS MapperMain: статус {value(r.get('module_status'))}, app_id {value(r.get('app_id'))}, "
                  f"прогресс {value(r.get('progress'))}, ошибка {r.get('error_info') or '—'} "
                  f"· {now-self.ros_record[1]:.1f} с назад" if r else "ROS MapperMain: нет свежего ответа")
        if m is None:
            rcm_text="RCM: нет свежего MapStatus"
        elif m.get("wire_empty"):
            rcm_text="RCM: пустой MapStatus (значения по умолчанию)"
        else:
            code=m.get("status")
            label=MAP_STATES[code] if type(code) is int and 0<=code<len(MAP_STATES) else "неизвестно"
            rcm_text=f"RCM: {label} ({value(code)}), карта {m.get('map_name') or '—'}, прогресс (сырой) {value(m.get('progress_raw'))}, ошибка {m.get('error_info') or '—'}"
        if snap.get("report_age") is not None:
            rcm_text+=f" · {snap['report_age']:.1f} с назад"
        _,verdict=mapping_comparison(self.ros_record,snap,now)
        self.mapping.set("\n".join((ros_text,rcm_text,verdict,
                         "Чтение ROS…" if self.busy else self.error or
                         "Сравнение по времени приёма; без регистрации карты и изменения состояния.")))
        context=commissioning_context(ros,now)
        def fmt(topic, keys):
            data=context[topic]
            if not data["fresh"]:
                return "/"+topic+": нет свежих данных"
            fields=data["fields"]
            return "/"+topic+": "+", ".join(f"{key}={value(fields[key])}" for key in keys)
        diag_lines=[
            fmt("status",("mode","error_type","raw_error_code","cs_isconnection","safety_plc_state")),
            fmt("app_running_status",("master_mode","navigation_mode","sub_nav_mode","current_map","device_status","error_level")),
            fmt("localizer_pose",("map_id","kuka_localizer_pose_quality","fps")),
            fmt("localizer_pose_ext",("map_match_rate","pose_confidence","pose_source")),
            fmt("planningStatus",("task_status","safe_status","error_type","error_code","remote_control_status")),
        ]
        self.diagnostic.set("\n".join(diag_lines))
        self.report_text="\n".join((self.header.get(),self.context.get(),self.diagnostic.get(),self.mapping.get(),
            "Условия стендового preflight (наблюдение):",
            *(f"{r.state}: {r.field}={value(r.actual)}; ожидается {value(r.expected)}" for r in rows)))
        self.timer=self.window.after(400,self.refresh)

    def destroyed(self,event):
        if event.widget is self.window:
            self.rcm.close()
            if self.timer is not None:
                self.window.after_cancel(self.timer)
                self.timer=None

    def close(self):
        self.rcm.close()
        if self.timer is not None:
            self.window.after_cancel(self.timer)
            self.timer=None
        self.window.destroy()
