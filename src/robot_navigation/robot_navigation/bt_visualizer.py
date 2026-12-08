"""Visualizador grafico em tempo real da Arvore de Comportamentos (BehaviorTree.CPP v3).

Assina:
  - /warehouse_bt/status (std_msgs/String JSON): estrutura da arvore + estado de cada no
  - /challenge04/score   (std_msgs/String JSON): pontuacao e cronometro ao vivo

Usa apenas a biblioteca padrao tkinter + rclpy (sem conflitos de Qt com Gazebo/RViz).
"""
import json
import tkinter as tk

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


STATUS_STYLE = {
    'IDLE':    {'fill': '#1e2433', 'border': '#64748b', 'text': '#cbd5e1', 'badge': '#475569'},
    'RUNNING': {'fill': '#3f2e08', 'border': '#f59e0b', 'text': '#fef3c7', 'badge': '#d97706'},
    'SUCCESS': {'fill': '#0f2e1d', 'border': '#22c55e', 'text': '#dcfce7', 'badge': '#16a34a'},
    'FAILURE': {'fill': '#3b1519', 'border': '#ef4444', 'text': '#fee2e2', 'badge': '#dc2626'},
}


def node_badge(node):
    """Retorna simbolo curto para identificar o tipo de no BT no diagrama."""
    reg = node.get('registration', '')
    ntype = node.get('type', '')
    if 'ReactiveFallback' in reg:
        return '?⚡ ReactiveFallback'
    if 'Fallback' in reg:
        return '? Fallback'
    if 'Sequence' in reg:
        return '→ Sequence'
    if 'Retry' in reg:
        return '↻ Retry'
    if ntype == 'Condition':
        return '◆ Condition'
    if ntype == 'Action':
        return '▶ Action'
    return reg or ntype


def compute_layout(tree):
    """Calcula posicoes normalizadas (col, depth) para cada no da arvore.

    Retorna (nodes_info, edges, max_col, max_depth), onde cada folha ocupa
    uma coluna e cada pai fica centralizado acima dos seus filhos.
    """
    if not tree:
        return [], [], 1.0, 0

    nodes_info = []
    edges = []
    next_leaf = [0]
    max_depth = [0]

    def visit(node, depth):
        max_depth[0] = max(max_depth[0], depth)
        children = node.get('children') or []
        if not children:
            col = float(next_leaf[0])
            next_leaf[0] += 1
        else:
            child_cols = []
            for child in children:
                c_col = visit(child, depth + 1)
                child_cols.append(c_col)
                edges.append((node.get('uid'), child.get('uid'), child.get('status', 'IDLE')))
            col = (child_cols[0] + child_cols[-1]) / 2.0

        nodes_info.append({
            'uid': node.get('uid'),
            'name': node.get('name', ''),
            'registration': node.get('registration', ''),
            'type': node.get('type', ''),
            'status': node.get('status', 'IDLE'),
            'col': col,
            'depth': depth,
        })
        return col

    visit(tree, 0)
    return nodes_info, edges, max(1.0, float(next_leaf[0])), max_depth[0]


class BtStatusSubscriber(Node):
    def __init__(self):
        super().__init__('warehouse_bt_visualizer')
        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.bt_state = None
        self.score_state = None
        self.dirty = False
        self.create_subscription(String, '/warehouse_bt/status', self._on_bt, latched)
        self.create_subscription(String, '/challenge04/score', self._on_score, latched)

    def _on_bt(self, msg):
        try:
            self.bt_state = json.loads(msg.data)
            self.dirty = True
        except json.JSONDecodeError:
            pass

    def _on_score(self, msg):
        try:
            self.score_state = json.loads(msg.data)
            self.dirty = True
        except json.JSONDecodeError:
            pass


class BtVisualizerApp:
    def __init__(self, ros_node):
        self.ros_node = ros_node
        self.root = tk.Tk()
        self.root.title('Arvore de Comportamentos — Tempo Real (BehaviorTree.CPP v3)')
        self.root.geometry('1280x780')
        self.root.configure(bg='#0f131c')

        # Barra de cima: fase, tarefa atual, fila do plano, estacao bloqueada e pontuacao.
        top = tk.Frame(self.root, bg='#161c2a', padx=12, pady=8)
        top.pack(fill=tk.X)

        self.phase_lbl = tk.Label(
            top, text='FASE: AGUARDANDO', bg='#1d4ed8', fg='white',
            font=('Sans', 11, 'bold'), padx=10, pady=4)
        self.phase_lbl.pack(side=tk.LEFT, padx=(0, 12))

        self.task_lbl = tk.Label(
            top, text='Tarefa: —', bg='#161c2a', fg='#f8fafc',
            font=('Sans', 11, 'bold'))
        self.task_lbl.pack(side=tk.LEFT, padx=10)

        self.queue_lbl = tk.Label(
            top, text='Plano: —', bg='#161c2a', fg='#93c5fd',
            font=('Sans', 10))
        self.queue_lbl.pack(side=tk.LEFT, padx=10)

        self.blocked_lbl = tk.Label(
            top, text='', bg='#161c2a', fg='#f87171',
            font=('Sans', 10, 'bold'))
        self.blocked_lbl.pack(side=tk.LEFT, padx=10)

        self.score_lbl = tk.Label(
            top, text='Pontuacao: 0.00 / 30.00', bg='#161c2a', fg='#4ade80',
            font=('Sans', 12, 'bold'))
        self.score_lbl.pack(side=tk.RIGHT)

        # Meio: desenho da arvore.
        self.canvas = tk.Canvas(self.root, bg='#0f131c', highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True, padx=10, pady=6)
        self.canvas.bind('<Configure>', lambda _e: self.redraw())

        # Embaixo: legenda das cores e as ultimas transicoes de estado.
        bottom = tk.Frame(self.root, bg='#161c2a', padx=10, pady=6)
        bottom.pack(fill=tk.X)

        legend = tk.Frame(bottom, bg='#161c2a')
        legend.pack(fill=tk.X, pady=(0, 4))
        tk.Label(legend, text='Estados dos nos:', bg='#161c2a', fg='#94a3b8',
                 font=('Sans', 9, 'bold')).pack(side=tk.LEFT, padx=(0, 8))
        for st, label in (('IDLE', 'IDLE'), ('RUNNING', 'RUNNING (executando)'),
                          ('SUCCESS', 'SUCCESS'), ('FAILURE', 'FAILURE')):
            style = STATUS_STYLE[st]
            tk.Label(
                legend, text=f'  {label}  ', bg=style['fill'], fg=style['text'],
                highlightbackground=style['border'], highlightthickness=2,
                font=('Sans', 9, 'bold'), padx=4, pady=1,
            ).pack(side=tk.LEFT, padx=4)

        self.log_text = tk.Text(
            bottom, height=3, bg='#0b0e16', fg='#cbd5e1',
            font=('Monospace', 9), relief=tk.FLAT, state=tk.DISABLED)
        self.log_text.pack(fill=tk.X)

        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.redraw()
        self.root.after(50, self.poll_ros)

    # tkinter e rclpy rodam na mesma thread: a cada 50 ms processa as mensagens
    # que chegaram e so redesenha se algo mudou.
    def poll_ros(self):
        if not rclpy.ok():
            self.root.quit()
            return
        rclpy.spin_once(self.ros_node, timeout_sec=0.0)
        if self.ros_node.dirty:
            self.ros_node.dirty = False
            self.update_hud()
            self.redraw()
        self.root.after(50, self.poll_ros)

    def update_hud(self):
        bt = self.ros_node.bt_state or {}
        sc = self.ros_node.score_state or {}

        phase = bt.get('phase', 'AGUARDANDO')
        finished = bt.get('finished', False)
        if finished:
            self.phase_lbl.config(text='FASE: CONCLUIDA', bg='#15803d')
        elif phase == 'DYNAMIC':
            self.phase_lbl.config(text='FASE: DINAMICA (REPLANEJADA)', bg='#c2410c')
        else:
            self.phase_lbl.config(text=f'FASE: {phase}', bg='#1d4ed8')

        cur_t = bt.get('current_task') or '—'
        cur_s = bt.get('current_station') or '—'
        done = bt.get('completed_tasks') or []
        self.task_lbl.config(text=f'Atual: {cur_t} @ {cur_s}  |  Concluidas: {len(done)}/7')

        queue = bt.get('planned_queue') or []
        self.queue_lbl.config(text='Fila: ' + (' → '.join(queue) if queue else 'vazia'))

        blocked = bt.get('blocked_stations') or []
        self.blocked_lbl.config(
            text=('Interditada: ' + ', '.join(blocked)) if blocked else '')

        if sc:
            total = sc.get('total', 0.0)
            elapsed = sc.get('elapsed_sec', 0.0)
            self.score_lbl.config(text=f'Pontuacao: {total:.2f} / 30.00  ({elapsed:.1f}s)')

        transitions = bt.get('transitions') or []
        self.log_text.config(state=tk.NORMAL)
        self.log_text.delete('1.0', tk.END)
        self.log_text.insert(tk.END, '\n'.join(transitions[-3:]))
        self.log_text.config(state=tk.DISABLED)

    def redraw(self):
        self.canvas.delete('all')
        w = max(self.canvas.winfo_width(), 400)
        h = max(self.canvas.winfo_height(), 220)

        bt = self.ros_node.bt_state
        if not bt or not bt.get('tree'):
            self.canvas.create_text(
                w / 2, h / 2,
                text='Aguardando /warehouse_bt/status (warehouse_bt_node)...\n'
                     'A Arvore de Comportamentos aparecera aqui em tempo real assim que a missao iniciar.',
                fill='#94a3b8', font=('Sans', 13), justify=tk.CENTER,
            )
            return

        nodes, edges, cols, max_depth = compute_layout(bt['tree'])
        pad_x, pad_y = 18, 10
        usable_w = max(200, w - 2 * pad_x)
        usable_h = max(160, h - 2 * pad_y)
        col_w = usable_w / max(cols, 1.0)
        row_h = usable_h / max(max_depth + 1, 1)

        box_w = min(148, max(88, col_w - 8))
        box_h = min(44, max(28, row_h * 0.76))

        pos = {}
        for n in nodes:
            cx = pad_x + (n['col'] + 0.5) * col_w
            cy = pad_y + (n['depth'] + 0.5) * row_h
            pos[n['uid']] = (cx, cy)

        # Desenha as arestas pai -> filho
        for p_uid, c_uid, c_status in edges:
            if p_uid not in pos or c_uid not in pos:
                continue
            x1, y1 = pos[p_uid]
            x2, y2 = pos[c_uid]
            y1_b = y1 + box_h / 2
            y2_t = y2 - box_h / 2
            ym = (y1_b + y2_t) / 2
            edge_color = STATUS_STYLE.get(c_status, STATUS_STYLE['IDLE'])['border']
            edge_width = 3 if c_status in ('RUNNING', 'SUCCESS') else 1.5
            self.canvas.create_line(
                x1, y1_b, x1, ym, x2, ym, x2, y2_t,
                fill=edge_color, width=edge_width, smooth=False,
            )

        # Caixas dos nos, coloridas pelo estado (borda mais grossa em RUNNING)
        for n in nodes:
            cx, cy = pos[n['uid']]
            st = n['status']
            style = STATUS_STYLE.get(st, STATUS_STYLE['IDLE'])
            x0, y0 = cx - box_w / 2, cy - box_h / 2
            x1, y1 = cx + box_w / 2, cy + box_h / 2
            border_w = 3.0 if st == 'RUNNING' else 1.8

            self.canvas.create_rectangle(
                x0, y0, x1, y1,
                fill=style['fill'], outline=style['border'], width=border_w,
            )
            # Faixa superior com tipo do no (Sequence, ReactiveFallback, Action...)
            header_h = 13
            self.canvas.create_rectangle(
                x0 + 1, y0 + 1, x1 - 1, y0 + header_h,
                fill=style['badge'], outline='',
            )
            badge = node_badge(n)
            self.canvas.create_text(
                cx, y0 + header_h / 2 + 0.5, text=badge[:19],
                fill='#ffffff', font=('Sans', 7, 'bold'),
            )
            # Nome do no na arvore
            label = n['name']
            if len(label) > 18:
                label = label[:17] + '…'
            self.canvas.create_text(
                cx, y0 + header_h + (box_h - header_h) * 0.40, text=label,
                fill=style['text'], font=('Sans', 8, 'bold'),
            )
            self.canvas.create_text(
                cx, y1 - 6, text=st,
                fill=style['border'], font=('Sans', 6, 'bold'),
            )

    def close(self):
        self.root.quit()

    def run(self):
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    node = BtStatusSubscriber()
    try:
        app = BtVisualizerApp(node)
        app.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
