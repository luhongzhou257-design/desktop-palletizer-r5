using System;
using System.Diagnostics;
using System.Drawing;
using System.Globalization;
using System.IO.Ports;
using System.Text;
using System.Windows.Forms;

internal sealed class Remote : Form
{
    private static readonly Color Background = Color.FromArgb(235, 241, 245);
    private static readonly Color Ink = Color.FromArgb(24, 43, 56);
    private static readonly Color Blue = Color.FromArgb(13, 88, 125);
    private static readonly Color Red = Color.FromArgb(170, 44, 39);
    private readonly string[,] testValues = { { "1400", "1500", "1600" }, { "1400", "1500", "1600" }, { "600", "800", "800" } };
    private readonly string[,] workValues = new string[3, 3];
    private readonly int[,] activeLimits = new int[3, 3];
    private readonly TextBox[,] values = new TextBox[3, 3];
    private readonly Button[] arm = new Button[3], minus = new Button[3], plus = new Button[3];
    private readonly Label[] axisState = new Label[3];
    private readonly int[] target = new int[3];
    private readonly ComboBox ports = new ComboBox(), step = new ComboBox();
    private readonly RadioButton test = new RadioButton(), work = new RadioButton();
    private readonly Button refresh, connect, start, stop, grip, release;
    private readonly Label guide, status;
    private readonly System.Windows.Forms.Timer timer = new System.Windows.Forms.Timer();
    private readonly Stopwatch clock = Stopwatch.StartNew();
    private readonly StringBuilder line = new StringBuilder();
    private SerialPort serial;
    private bool identified, ready, discardLine;
    private string[,] displayedValues;
    private string pending;
    private int mode, mask, busy;
    private long openedAt, lastPing, lastReply, sentAt, helloAt;

    [STAThread]
    private static void Main()
    {
        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        Application.Run(new Remote());
    }

    private Remote()
    {
        Text = "R5 码垛机手动遥控器";
        Font = new Font("Microsoft YaHei UI", 10);
        ForeColor = Ink;
        BackColor = Background;
        AutoScaleMode = AutoScaleMode.Dpi;
        AutoScroll = true;
        ClientSize = new Size(900, 555);
        MinimumSize = new Size(740, 525);
        StartPosition = FormStartPosition.CenterScreen;

        var page = new TableLayoutPanel { Dock = DockStyle.Fill, AutoSize = true, ColumnCount = 1, Padding = new Padding(22, 12, 22, 12) };
        page.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
        page.RowStyles.Add(new RowStyle(SizeType.Absolute, 52));
        page.RowStyles.Add(new RowStyle(SizeType.Absolute, 47));
        page.RowStyles.Add(new RowStyle(SizeType.Absolute, 34));
        page.RowStyles.Add(new RowStyle(SizeType.Absolute, 215));
        page.RowStyles.Add(new RowStyle(SizeType.Absolute, 58));
        page.RowStyles.Add(new RowStyle(SizeType.Absolute, 52));
        page.RowStyles.Add(new RowStyle(SizeType.Absolute, 49));
        Controls.Add(page);

        var connection = Bar();
        connection.Controls.Add(Inline("串口"));
        SetCombo(ports, 104);
        connection.Controls.Add(ports);
        refresh = Action("刷新", 69, RefreshPorts, false);
        connect = Action("连接", 83, ToggleConnection, true);
        connection.Controls.AddRange(new Control[] { refresh, connect });
        page.Controls.Add(connection, 0, 0);

        var modes = Bar();
        test.Text = "单轴试机";
        test.AutoSize = true;
        test.Checked = true;
        test.Margin = new Padding(3, 10, 16, 0);
        work.Text = "手动码垛";
        work.AutoSize = true;
        work.Margin = new Padding(3, 10, 18, 0);
        start = Action("启用码垛模式", 154, StartWork, true);
        modes.Controls.AddRange(new Control[] { test, work, start, Inline("点动步长") });
        SetCombo(step, 88);
        step.Items.AddRange(new object[] { "5 μs", "10 μs", "20 μs" });
        step.SelectedIndex = 0;
        modes.Controls.Add(step);
        page.Controls.Add(modes, 0, 1);

        guide = Caption("");
        page.Controls.Add(guide, 0, 2);

        var axes = new TableLayoutPanel { Dock = DockStyle.Fill, BackColor = Color.White, ColumnCount = 8, RowCount = 4, Padding = new Padding(8, 3, 8, 3) };
        foreach (float width in new float[] { 14, 10, 10, 10, 15, 8, 8, 25 })
            axes.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, width));
        axes.RowStyles.Add(new RowStyle(SizeType.Absolute, 34));
        for (int row = 1; row <= 3; ++row) axes.RowStyles.Add(new RowStyle(SizeType.Percent, 100f / 3));
        string[] headers = { "轴", "下限 μs", "起始 μs", "上限 μs", "输出", "减", "加", "目标脉宽" };
        for (int col = 0; col < headers.Length; ++col) axes.Controls.Add(Caption(headers[col]), col, 0);
        string[] names = { "J1  回转", "J2  升降", "J3  夹爪" };
        for (int i = 0; i < names.Length; ++i)
        {
            int axis = i;
            axes.Controls.Add(Caption(names[i]), 0, i + 1);
            for (int col = 0; col < 3; ++col)
            {
                var edit = new TextBox { Anchor = AnchorStyles.Left | AnchorStyles.Right, MaxLength = 4, Margin = new Padding(2, 4, 7, 4), TextAlign = HorizontalAlignment.Center };
                values[i, col] = edit;
                axes.Controls.Add(edit, col + 1, i + 1);
            }
            arm[i] = Action("单轴试机", 94, delegate { ArmAxis(axis); }, true);
            minus[i] = Action("−", 48, delegate { Jog(axis, -1); }, false);
            plus[i] = Action("+", 48, delegate { Jog(axis, 1); }, false);
            axes.Controls.Add(arm[i], 4, i + 1);
            axes.Controls.Add(minus[i], 5, i + 1);
            axes.Controls.Add(plus[i], 6, i + 1);
            axisState[i] = Caption("无输出");
            axes.Controls.Add(axisState[i], 7, i + 1);
        }
        page.Controls.Add(axes, 0, 3);

        var actions = Bar();
        grip = Action("夹住 600 μs", 149, delegate { Send("GRIP 600", "GRIP"); }, true);
        release = Action("松开 800 μs", 149, delegate { Send("GRIP 800", "GRIP"); }, true);
        stop = Action("停止输出  Esc", 166, Stop, true, Red);
        actions.Controls.AddRange(new Control[] { grip, release, stop });
        page.Controls.Add(actions, 0, 4);

        status = Caption("未连接 · 请选择 Uno 串口");
        status.BackColor = Ink;
        status.ForeColor = Color.White;
        status.Padding = new Padding(10, 0, 0, 0);
        page.Controls.Add(status, 0, 5);
        var warning = Caption("目标脉宽是指令值。停止输出后升降和夹爪会失去主动保持，请先托住载荷。");
        warning.AutoEllipsis = false;
        page.Controls.Add(warning, 0, 6);

        workValues[2, 0] = "600";
        workValues[2, 2] = "800";
        test.CheckedChanged += delegate { ChangeProfile(); };
        timer.Interval = 35;
        timer.Tick += delegate { PollSerial(); };
        RefreshPorts();
        ChangeProfile();
        timer.Start();
        FormClosing += delegate { Disconnect(null); };
    }

    private static FlowLayoutPanel Bar()
    {
        return new FlowLayoutPanel { Dock = DockStyle.Fill, WrapContents = false, Margin = new Padding(0) };
    }

    private static Label Caption(string text)
    {
        return new Label { Text = text, Dock = DockStyle.Fill, TextAlign = ContentAlignment.MiddleLeft, AutoEllipsis = true };
    }

    private static Label Inline(string text)
    {
        return new Label { Text = text, AutoSize = true, Margin = new Padding(5, 10, 7, 0) };
    }

    private static void SetCombo(ComboBox combo, int width)
    {
        combo.DropDownStyle = ComboBoxStyle.DropDownList;
        combo.Width = width;
        combo.Margin = new Padding(2, 6, 10, 0);
    }

    private static Button Action(string label, int width, Action action, bool primary, Color? accent = null)
    {
        Color activeColor = accent ?? Blue;
        Color border = Color.FromArgb(160, 180, 191);
        var button = new Button
        {
            Text = label, Width = width, Height = 35, Dock = DockStyle.None, Anchor = AnchorStyles.None,
            FlatStyle = FlatStyle.Flat, BackColor = primary ? activeColor : Color.White,
            ForeColor = primary ? Color.White : Ink, Margin = new Padding(3, 3, 7, 3)
        };
        button.FlatAppearance.BorderColor = primary ? activeColor : border;
        button.EnabledChanged += delegate
        {
            button.BackColor = button.Enabled && primary ? activeColor : button.Enabled ? Color.White : Background;
            button.FlatAppearance.BorderColor = button.Enabled && primary ? activeColor : border;
        };
        button.Click += delegate { action(); };
        return button;
    }

    private void ChangeProfile()
    {
        if (displayedValues != null)
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    displayedValues[i, j] = values[i, j].Text;
        displayedValues = test.Checked ? testValues : workValues;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                values[i, j].Text = displayedValues[i, j] ?? "";
        if (test.Checked)
        {
            guide.Text = "单轴每次输出约 1 秒。填好起始值后，可直接按 − / + 点动。";
        }
        else
        {
            guide.Text = "填入实装标定值。启用模式后各轴单独接管，接管后持续保持。";
        }
        UpdateControls();
    }

    private void RefreshPorts()
    {
        string previous = ports.SelectedItem as string;
        string[] detected = SerialPort.GetPortNames();
        Array.Sort(detected, StringComparer.OrdinalIgnoreCase);
        ports.Items.Clear();
        foreach (string name in detected)
            if (!ports.Items.Contains(name)) ports.Items.Add(name);
        if (previous != null && ports.Items.Contains(previous)) ports.SelectedItem = previous;
        else if (ports.Items.Contains("COM5")) ports.SelectedItem = "COM5";
        else if (ports.Items.Count == 1) ports.SelectedIndex = 0;
    }

    private void ToggleConnection()
    {
        if (serial != null)
        {
            Disconnect("已断开。如在带载，请确认载荷已托住。");
            return;
        }
        if (ports.SelectedIndex < 0)
        {
            status.Text = "请插入 Uno、刷新并选择对应串口。";
            return;
        }
        try
        {
            serial = new SerialPort((string)ports.SelectedItem, 115200) { NewLine = "\n", WriteTimeout = 120, DtrEnable = true };
            serial.Open();
            openedAt = clock.ElapsedMilliseconds;
            helloAt = 0;
            status.Text = "正在识别 R5 手动遥控固件…";
            UpdateControls();
        }
        catch (Exception error)
        {
            Disconnect("打开串口失败 · " + error.Message);
        }
    }

    private void Disconnect(string reason)
    {
        if (serial != null)
        {
            // Terminate any partial line before requesting stop.
            try { if (identified && serial.IsOpen) serial.Write("\nSTOP\n"); } catch { }
            try { serial.Dispose(); } catch { }
        }
        serial = null;
        ready = identified = discardLine = false;
        pending = null;
        line.Clear();
        mode = mask = busy = 0;
        Array.Clear(target, 0, target.Length);
        if (reason != null) status.Text = reason;
        UpdateControls();
    }

    private void PollSerial()
    {
        if (serial == null) return;
        try
        {
            long now = clock.ElapsedMilliseconds;
            if (!serial.IsOpen) throw new InvalidOperationException("串口已关闭");
            foreach (char c in serial.ReadExisting())
            {
                if (c == '\r') continue;
                if (c == '\n')
                {
                    if (!discardLine) Receive(line.ToString());
                    line.Clear();
                    discardLine = false;
                    if (serial == null) return;
                }
                else if (line.Length < 96 && !discardLine) line.Append(c);
                else discardLine = true;
            }
            if (!ready)
            {
                if (now - openedAt >= 5000)
                {
                    Disconnect("未识别到遥控固件 · 请检查串口并上传 ManualRemoteR5。");
                    return;
                }
                if (!identified && now - openedAt >= 1200 && now - helloAt >= 300)
                {
                    serial.Write("\nHELLO\n");
                    helloAt = now;
                }
                return;
            }
            if (now - lastReply >= 550 || (pending != null && now - sentAt >= 550))
            {
                Disconnect("通信超时 · 已停止心跳，请托住载荷并检查接线。");
                return;
            }
            if (now - lastPing >= 140)
            {
                serial.WriteLine("PING");
                lastPing = now;
            }
        }
        catch (Exception error)
        {
            Disconnect("串口连接中断 · " + error.Message);
        }
    }

    private void Receive(string response)
    {
        if (!identified && response == "R5REMOTE 1")
        {
            identified = true;
            Send("STOP", "STOP");
            return;
        }
        if (!identified) return;
        if (response == "TIMEOUT LINK" || response == "TIMEOUT TEST")
        {
            status.Text = response == "TIMEOUT TEST" ? "单轴试机结束 · 输出已撤销" : "连接超时 · 固件已撤销输出";
            return;
        }
        if (response == "ERR COMMAND")
        {
            if (pending != "STOP") pending = null;
            status.Text = "固件拒绝了指令 · 请检查模式、校准范围或等待当前动作结束。";
            UpdateControls();
            return;
        }
        string[] parts = response.Split(' ');
        bool ack = parts[0] == "ACK";
        int offset = ack ? 2 : 1;
        if ((!ack && parts[0] != "STATE") || parts.Length != offset + 6) return;
        int[] numbers = new int[6];
        for (int i = 0; i < numbers.Length; ++i)
            if (!Parse(parts[i + offset], out numbers[i])) return;
        if (numbers[0] > 2 || numbers[1] > 7 || numbers[2] > 7 || (numbers[2] & ~numbers[1]) != 0) return;
        mode = numbers[0];
        mask = numbers[1];
        busy = numbers[2];
        Array.Copy(numbers, 3, target, 0, 3);
        lastReply = clock.ElapsedMilliseconds;
        if (ack && pending == parts[1])
        {
            pending = null;
            if (mode == 1 && (parts[1] == "TEST" || parts[1] == "JOG"))
                for (int i = 0; i < target.Length; ++i)
                    if ((mask & (1 << i)) != 0)
                        values[i, 1].Text = target[i].ToString(CultureInfo.InvariantCulture);
            if (!ready && parts[1] == "STOP" && mode == 0 && mask == 0)
            {
                ready = true;
                status.Text = serial.PortName + " 已连接 · 三轴无输出";
            }
            else if (parts[1] == "STOP") status.Text = "已停止 · 三轴 PWM 输出已撤销";
            else if (parts[1] == "WORK") status.Text = "手动码垛已启用 · 请逐轴接管";
            else status.Text = mode == 1 ? "单轴试机中 · 到时自动撤销输出" : "手动码垛 · 已接管的轴持续保持";
        }
        UpdateControls();
    }

    private void Send(string command, string kind)
    {
        if (!identified || serial == null) return;
        try
        {
            serial.WriteLine(command);
            pending = kind;
            sentAt = clock.ElapsedMilliseconds;
            UpdateControls();
        }
        catch (Exception error)
        {
            Disconnect("发送失败 · " + error.Message);
        }
    }

    private static bool Parse(string value, out int number)
    {
        return int.TryParse(value.Trim(), NumberStyles.None, CultureInfo.InvariantCulture, out number);
    }

    private bool AppendRange(StringBuilder command, int axis, int delta = 0)
    {
        int low, initial, high;
        if (!Parse(values[axis, 0].Text, out low) || !Parse(values[axis, 1].Text, out initial) ||
            !Parse(values[axis, 2].Text, out high) || low < 544 || high > 2400 ||
            low >= high || initial < low || initial > high)
        {
            status.Text = "请检查 J" + (axis + 1) + " 的下限、起始、上限。起始值须在上下限内。";
            return false;
        }
        int next = Math.Max(low, Math.Min(high, initial + delta));
        if (delta != 0 && next == initial)
        {
            status.Text = "J" + (axis + 1) + (delta < 0 ? " 已到下限" : " 已到上限");
            return false;
        }
        command.AppendFormat(CultureInfo.InvariantCulture, " {0} {1} {2}", low, next, high);
        activeLimits[axis, 0] = low;
        activeLimits[axis, 2] = high;
        return true;
    }

    private void StartWork()
    {
        var command = new StringBuilder("WORK");
        for (int i = 0; i < 3; ++i)
            if (!AppendRange(command, i)) return;
        if (MessageBox.Show(this, "请确认三轴已在实装状态标定行程，供电已验证能支持三轴同时保持。各轴第一次接管会直接输出起始值，请先将机构放在对应起始位置。", "启用手动码垛", MessageBoxButtons.OKCancel, MessageBoxIcon.Information, MessageBoxDefaultButton.Button2) != DialogResult.OK)
            return;
        if (ready && mode == 0 && pending == null) Send(command.ToString(), "WORK");
    }

    private void ArmAxis(int axis)
    {
        if (!arm[axis].Enabled) return;
        if (!test.Checked)
        {
            Send("ARM " + (axis + 1), "ARM");
            return;
        }
        StartTest(axis, 0);
    }

    private void StartTest(int axis, int delta)
    {
        var command = new StringBuilder("TEST " + (axis + 1));
        if (AppendRange(command, axis, delta)) Send(command.ToString(), "TEST");
    }

    private void Jog(int axis, int direction)
    {
        if (!(direction < 0 ? minus[axis].Enabled : plus[axis].Enabled)) return;
        int[] steps = { 5, 10, 20 };
        int delta = direction * steps[step.SelectedIndex];
        if (mode == 0 && test.Checked)
            StartTest(axis, delta);
        else
            Send("JOG " + (axis + 1) + " " + delta, "JOG");
    }

    private void Stop()
    {
        if (identified && pending != "STOP")
        {
            try { serial.Write("\n"); }
            catch (Exception error) { Disconnect("串口连接中断 · " + error.Message); return; }
            Send("STOP", "STOP");
        }
    }

    protected override bool ProcessCmdKey(ref Message message, Keys keyData)
    {
        if (keyData == Keys.Escape && identified)
        {
            Stop();
            return true;
        }
        return base.ProcessCmdKey(ref message, keyData);
    }

    private void UpdateControls()
    {
        bool actionAllowed = ready && pending == null && busy == 0;
        bool idleTest = test.Checked && mode == 0;
        bool canChangeProfile = mode == 0 && pending == null;
        ports.Enabled = refresh.Enabled = serial == null;
        connect.Text = serial == null ? "连接" : "断开";
        test.Enabled = work.Enabled = canChangeProfile;
        start.Enabled = actionAllowed && mode == 0 && work.Checked;
        stop.Enabled = identified && pending != "STOP";
        grip.Enabled = actionAllowed && mode == 2 && (mask & 4) != 0 && activeLimits[2, 0] <= 600 && activeLimits[2, 2] >= 600;
        release.Enabled = actionAllowed && mode == 2 && (mask & 4) != 0 && activeLimits[2, 0] <= 800 && activeLimits[2, 2] >= 800;
        for (int i = 0; i < 3; ++i)
        {
            bool armed = (mask & (1 << i)) != 0;
            for (int j = 0; j < 3; ++j) values[i, j].ReadOnly = !canChangeProfile;
            arm[i].Text = test.Checked ? "试机" : "接管";
            arm[i].Enabled = actionAllowed && !armed && (idleTest || mode == 2);
            int low = activeLimits[i, 0];
            int high = activeLimits[i, 2];
            minus[i].Enabled = actionAllowed && (idleTest || (armed && target[i] > low));
            plus[i].Enabled = actionAllowed && (idleTest || (armed && target[i] < high));
            axisState[i].Text = armed ? target[i] + " μs  ·  " + ((busy & (1 << i)) != 0 ? "调整中" : "已输出") : "无输出";
        }
    }
}
