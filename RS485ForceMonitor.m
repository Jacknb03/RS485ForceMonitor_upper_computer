classdef RS485ForceMonitor < handle
    % 485转USB力传感器实时监测系统

    
    properties
        % 串口通信
        serialObj
        comPort = 'COM7'      
        baudRate = 19200      % 
        dataBits = 8
        stopBits = 1
        parity = 'none'       % 无校验
        
        % Modbus寄存器地址（根据说明书）
        regAddresses = struct(...
            'forceValueFloat', 256, ...    % Float型测量值地址 (0x0100)
            'forceValueLong', 768, ...     % Long型测量值地址 (0x0300)
            'zeroRange', 800, ...          % 零位范围 (0x0320)
            'zeroTrack', 204, ...          % 零位跟踪 (0x00CC)
            'deviceAddr', 1 ...            % 设备地址，默认1
        )
        
        % 数据存储
        timeBuffer
        forceBuffer
        bufferSize = 2000
        currentIndex = 1
        startTime
        
        % 传感器配置
        sensorCount = 7
        sensorAddresses = [1, 2, 3, 4, 5, 6, 7]  % 传感器Modbus地址
        
        % 图形界面
        mainFigure
        axesHandles
        lineHandles
        displayTimer
        
        % 系统参数
        sampleInterval = 0.1      % 采集间隔增加到0.1秒，避免冲突
        displayInterval = 0.1     % 显示更新间隔
        displayDuration = 30      % 显示时长(s)
        
        % 状态标志
        isRunning = false
        dataCount = 0
        isSimulation = false
        
        % 标定相关
        calibrationFactors = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0] % 标定系数
        calibrationOffsets = [0, 0, 0, 0, 0, 0, 0]               % 零点偏移
        
        % 通信状态
        isReading = false  % 防止重复读取
        lastReadTime = 0   % 上次读取时间
    end
    
    methods
        function obj = RS485ForceMonitor(comPort, baudRate)
            if nargin >= 1
                obj.comPort = comPort;
            end
            if nargin >= 2
                obj.baudRate = baudRate;
            end
            
            obj.initializeSystem();
            obj.setupGUI();
            obj.setupDataBuffers();
        end
        
        function initializeSystem(obj)
            fprintf('正在初始化485力传感器监测系统...\n');
            fprintf('端口: %s, 波特率: %d\n', obj.comPort, obj.baudRate);
            
            obj.connectSerialPort();
            obj.startTime = tic;
            fprintf('系统初始化完成\n');
        end

      %%  
function connectSerialPort(obj)
    try
        if ~isempty(obj.serialObj) && isvalid(obj.serialObj)
            delete(obj.serialObj);
        end
        
        obj.serialObj = serialport(obj.comPort, obj.baudRate);
        obj.serialObj.DataBits = obj.dataBits;
        obj.serialObj.StopBits = obj.stopBits;
        obj.serialObj.Parity = obj.parity;
        obj.serialObj.Timeout = 2;
        
        % 配置回调函数用于调试
        configureCallback(obj.serialObj, "terminator", @obj.serialDebugCallback);
        
        fprintf('串口连接成功: %s\n', obj.comPort);
        obj.isSimulation = false; % 确保模拟模式被关闭
        
    catch ME
        fprintf('串口连接失败: %s\n', ME.message);
        fprintf('启用模拟模式\n');
        obj.isSimulation = true;
        obj.serialObj = []; % 明确设置为空
    end
end
        
        function serialDebugCallback(obj, src, ~)
            % 串口调试回调函数，用于查看原始数据
            if src.NumBytesAvailable > 0 && ~obj.isReading
                data = read(src, src.NumBytesAvailable, "uint8");
                fprintf('收到原始数据: ');
                fprintf('%02X ', data);
                fprintf('\n');
            end
        end
        
        function setupDataBuffers(obj)
            obj.timeBuffer = zeros(obj.bufferSize, 1);
            obj.forceBuffer = zeros(obj.bufferSize, obj.sensorCount);
            obj.forceBuffer(:) = NaN;
        end
        
        function setupGUI(obj)
            obj.mainFigure = figure('Name', '485力传感器实时监测系统 (Modbus RTU)', ...
                'NumberTitle', 'off', ...
                'Position', [100, 100, 1400, 800], ...
                'CloseRequestFcn', @(~,~) obj.closeSystem());
            
            obj.createControlPanel();
            obj.createSensorDisplays();
            obj.createStatusBar();
        end
        
        function createControlPanel(obj)
            controlPanel = uipanel('Title', '系统控制', ...
                'Position', [0.02, 0.88, 0.96, 0.10]);
            
            % 基本功能按钮
            uicontrol('Parent', controlPanel, ...
                'Style', 'pushbutton', ...
                'String', '开始采集', ...
                'Position', [20, 20, 80, 30], ...
                'Callback', @(~,~) obj.toggleAcquisition(), ...
                'Tag', 'startButton');
            
            uicontrol('Parent', controlPanel, ...
                'Style', 'pushbutton', ...
                'String', '保存数据', ...
                'Position', [120, 20, 80, 30], ...
                'Callback', @(~,~) obj.saveData());
            
            uicontrol('Parent', controlPanel, ...
                'Style', 'pushbutton', ...
                'String', '测试通信', ...
                'Position', [220, 20, 80, 30], ...
                'Callback', @(~,~) obj.testCommunication());
            
            % 清零功能
            uicontrol('Parent', controlPanel, ...
                'Style', 'pushbutton', ...
                'String', '硬件清零', ...
                'Position', [320, 20, 80, 30], ...
                'Callback', @(~,~) obj.hardwareZero());
            
            % 软件标定功能
            uicontrol('Parent', controlPanel, ...
                'Style', 'pushbutton', ...
                'String', '软件标定', ...
                'Position', [420, 20, 80, 30], ...
                'Callback', @(~,~) obj.softwareCalibration());
            
            uicontrol('Parent', controlPanel, ...
                'Style', 'pushbutton', ...
                'String', '软件调零', ...
                'Position', [520, 20, 80, 30], ...
                'Callback', @(~,~) obj.softwareZero());
            
            % 清空数据按钮
            uicontrol('Parent', controlPanel, ...
                'Style', 'pushbutton', ...
                'String', '清空数据', ...
                'Position', [620, 20, 80, 30], ...
                'Callback', @(~,~) obj.clearData());
            
            % 状态显示
            uicontrol('Parent', controlPanel, ...
                'Style', 'text', ...
                'String', '模式: 软件标定', ...
                'Position', [720, 25, 120, 25], ...
                'FontWeight', 'bold', ...
                'ForegroundColor', [0, 0.5, 0]);
        end
        
        function createSensorDisplays(obj)
            obj.axesHandles = gobjects(1, obj.sensorCount);
            obj.lineHandles = gobjects(1, obj.sensorCount);
            
            % 调整图形区域位置，给更多垂直空间
            graphPanel = uipanel('Parent', obj.mainFigure, ...
                'Position', [0.02, 0.12, 0.96, 0.75], ...
                'Title', '传感器数据实时显示', ...
                'FontSize', 12, 'FontWeight', 'bold');
            
            % 布局位置
            positions = [
                0.04, 0.72, 0.28, 0.24;   % 传感器1: 左上方
                0.37, 0.72, 0.28, 0.24;   % 传感器2: 中上方
                0.70, 0.72, 0.28, 0.24;   % 传感器3: 右上方
                0.04, 0.38, 0.28, 0.24;   % 传感器4: 左中
                0.37, 0.38, 0.28, 0.24;   % 传感器5: 中中
                0.70, 0.38, 0.28, 0.24;   % 传感器6: 右中
                0.37, 0.04, 0.28, 0.24    % 传感器7: 底部居中
            ];
            
            for i = 1:obj.sensorCount
                obj.axesHandles(i) = axes('Parent', graphPanel, ...
                    'Position', positions(i, :));
                obj.lineHandles(i) = plot(NaN, NaN, 'b-', 'LineWidth', 1.5);
                
                % 设置标题和坐标轴标签
                title(sprintf('传感器 %d', i), 'FontSize', 9, 'FontWeight', 'bold');
                xlabel('时间 (s)', 'FontSize', 8);
                ylabel('测量值', 'FontSize', 8);
                grid on;
                
                xlim([0, obj.displayDuration]);
            end
        end
        
        function createStatusBar(obj)
            statusPanel = uipanel('Title', '系统状态', ...
                'Position', [0.02, 0.02, 0.96, 0.06]);
            
            uicontrol('Parent', statusPanel, ...
                'Style', 'text', ...
                'String', '数据点数: 0', ...
                'Position', [20, 15, 120, 20], ...
                'Tag', 'dataCountText');
            
            uicontrol('Parent', statusPanel, ...
                'Style', 'text', ...
                'String', '状态: 已停止', ...
                'Position', [150, 15, 120, 20], ...
                'Tag', 'statusText');
            
            uicontrol('Parent', statusPanel, ...
                'Style', 'text', ...
                'String', '连接: 未连接', ...
                'Position', [280, 15, 200, 20], ...
                'Tag', 'connectionText');
        end
        
        function testCommunication(obj)
            % 测试与传感器的通信
            fprintf('开始通信测试...\n');
            
            % 临时关闭回调防止干扰
            if ~obj.isSimulation && ~isempty(obj.serialObj) && isvalid(obj.serialObj)
                configureCallback(obj.serialObj, "off");
            end
            
            % 测试读取所有通道数据
            fprintf('测试所有通道读取...\n');
            allForces = obj.readAllChannelsFloat(1);
            
            if ~isnan(allForces(1))
                for i = 1:min(obj.sensorCount, length(allForces))
                    if ~isnan(allForces(i))
                        fprintf('  通道 %d: %.6f (应用标定后: %.6f)\n', i, allForces(i), ...
                            allForces(i) * obj.calibrationFactors(i) + obj.calibrationOffsets(i));
                    else
                        fprintf('  通道 %d: 读取失败\n', i);
                    end
                end
            else
                fprintf('  所有通道读取失败\n');
            end
            
            % 单独测试传感器7
            fprintf('单独测试传感器7...\n');
            sensor7Value = obj.readSensor7Float();
            if ~isnan(sensor7Value)
                fprintf('  传感器7: %.6f (应用标定后: %.6f)\n', sensor7Value, ...
                    sensor7Value * obj.calibrationFactors(7) + obj.calibrationOffsets(7));
            else
                fprintf('  传感器7: 读取失败\n');
            end
            
            % 重新启用回调
            if ~obj.isSimulation && ~isempty(obj.serialObj) && isvalid(obj.serialObj)
                configureCallback(obj.serialObj, "terminator", @obj.serialDebugCallback);
            end
        end
   %%
   function forces = readAllChannelsFloat(obj, sensorAddr)
    % 一次性读取所有9个通道的Float型数据（不包括传感器7）
    forces = NaN(1, 9); % 返回9个通道的数据
    
    if obj.isSimulation
        % 模拟数据 - 基于实际传感器输出范围
        for i = 1:9
            forces(i) = -0.1 - rand() * 0.3; % 模拟负值
        end
        return;
    end
    
    if isempty(obj.serialObj) || ~isvalid(obj.serialObj) || obj.isReading
        return;
    end
    
    obj.isReading = true;
    
    try
        % 清空缓冲区
        if obj.serialObj.NumBytesAvailable > 0
            read(obj.serialObj, obj.serialObj.NumBytesAvailable, "uint8");
        end
        
        % 发送Float型命令: 01 03 01 00 00 12 C4 3B
        cmd = uint8([1, 3, 1, 0, 0, 18, 196, 59]);
        
        % 发送命令
        flush(obj.serialObj);
        write(obj.serialObj, cmd, "uint8");
        
        % 等待响应 - 增加等待时间
        maxWaitTime = 0.5; % 最大等待0.5秒
        startWait = tic;
        while obj.serialObj.NumBytesAvailable < 41 && toc(startWait) < maxWaitTime
            pause(0.01);
        end
        
        if obj.serialObj.NumBytesAvailable >= 41
            response = read(obj.serialObj, 41, "uint8"); % 只读取41字节
            
            % 验证响应格式: 01 03 24 [36字节数据] [2字节CRC]
            if length(response) == 41 && response(1) == sensorAddr && response(2) == 3
                % 数据字节数36 (0x24)
                dataLength = response(3);
                if dataLength == 36
                    % 提取36字节数据（从第4字节到第39字节）
                    dataBytes = response(4:39);
                    
                    % 调试输出原始字节
                    fprintf('前6个传感器原始字节数据: ');
                    for i = 1:min(6, 9)
                        startIdx = (i-1)*4 + 1;
                        endIdx = startIdx + 3;
                        if endIdx <= length(dataBytes)
                            byteData = dataBytes(startIdx:endIdx);
                            fprintf('Ch%d:[', i);
                            fprintf('%02X ', byteData);
                            fprintf('] ');
                        end
                    end
                    fprintf('\n');
                    
                    % 每4个字节为一个Float型数据（大端序）
                    for i = 1:9
                        startIdx = (i-1)*4 + 1;
                        endIdx = startIdx + 3;
                        if endIdx <= length(dataBytes)
                            byteData = dataBytes(startIdx:endIdx);
                            
                            % 正确解析Float数据
                            % 交换字节顺序（大端序转小端序）typecast好像会自动逆序，故先给它一个逆序
                            swappedBytes = byteData([4, 3, 2, 1]);
                            floatValue = typecast(uint8(swappedBytes), 'single');
                            rawValue = double(floatValue);
                            
                            % 异常值检测 
                            % 
                            if abs(rawValue) > 1e10
                                fprintf('警告: 通道%d原始值异常: %.6e\n', i, rawValue);
                                forces(i) = NaN;
                            else
                                forces(i) = rawValue;
                                % 0值也接受，传感器无负载
                            end
                        end
                    end
                    
                    % 调试输出解析后的值
                    fprintf('前6个传感器解析值: ');
                    for i = 1:min(6, length(forces))
                        if ~isnan(forces(i))
                            fprintf('Ch%d:%.6f ', i, forces(i));
                        else
                            fprintf('Ch%d:NaN ', i);
                        end
                    end
                    fprintf('\n');
                    
                else
                    fprintf('数据长度错误: 期望36字节，收到%d字节\n', dataLength);
                end
            else
                fprintf('响应格式错误，期望41字节，收到%d字节\n', length(response));
                if length(response) > 0
                    fprintf('响应头: %02X %02X %02X\n', response(1), response(2), response(3));
                end
            end
        else
            fprintf('数据不足，期望41字节，只有%d字节可用\n', obj.serialObj.NumBytesAvailable);
        end
        
    catch ME
        fprintf('读取所有通道Float型数据失败: %s\n', ME.message);
    end
    
    obj.isReading = false;
end

function forceValue = readSensor7Float(obj)
    % 读取传感器7的Float型值
    forceValue = NaN;
    
    if obj.isSimulation
        % 模拟数据 - 基于实际传感器输出范围
        forceValue = -0.1 - rand() * 0.3; % 模拟负值
        return;
    end
    
    if isempty(obj.serialObj) || ~isvalid(obj.serialObj) || obj.isReading
        return;
    end
    
    obj.isReading = true;
    
    try
        % 清空缓冲区
        if obj.serialObj.NumBytesAvailable > 0
            read(obj.serialObj, obj.serialObj.NumBytesAvailable, "uint8");
        end
        
        % 传感器7Float型命令: 07 03 0F A6 00 02 27 5A
        cmd = uint8([7, 3, 15, 166, 0, 2, 39, 90]);
        
        % 发送命令
        flush(obj.serialObj);
        write(obj.serialObj, cmd, "uint8");
        
        % 等待响应
        maxWaitTime = 0.5; % 最大等待0.5秒
        startWait = tic;
        while obj.serialObj.NumBytesAvailable < 9 && toc(startWait) < maxWaitTime
            pause(0.01);
        end
        
        if obj.serialObj.NumBytesAvailable >= 9
            response = read(obj.serialObj, 9, "uint8"); % 只读取9字节
            
            % 验证响应格式: 07 03 04 [4字节数据] [2字节CRC]
            if length(response) == 9 && response(1) == 7 && response(2) == 3
                dataLength = response(3);
                if dataLength == 4
                    % 提取4字节数据
                    dataBytes = response(4:7);
                    
                    % 调试输出原始字节
                    fprintf('传感器7原始字节数据: [');
                    fprintf('%02X ', dataBytes);
                    fprintf(']\n');
                    
                    % 解析Float数据
                    % 交换字节顺序（大端序转小端序）
                    swappedBytes = dataBytes([4, 3, 2, 1]);
                    floatValue = typecast(uint8(swappedBytes), 'single');
                    rawValue = double(floatValue);
                    
                    % 异常值检测
                    if abs(rawValue) > 1e10
                        fprintf('警告: 传感器7原始值异常: %.6e\n', rawValue);
                        forceValue = NaN;
                    else
                        forceValue = rawValue;
                        % 
                    end
                    
                    if ~isnan(forceValue)
                        fprintf('传感器7 解析Float值: %.6f\n', forceValue);
                    end
                    
                else
                    fprintf('传感器7数据长度错误: 期望4字节，收到%d字节\n', dataLength);
                end
            else
                fprintf('传感器7响应格式错误，收到%d字节\n', length(response));
                if length(response) > 0
                    fprintf('响应头: %02X %02X %02X\n', response(1), response(2), response(3));
                end
            end
        else
            fprintf('传感器7数据不足，期望9字节，只有%d字节可用\n', obj.serialObj.NumBytesAvailable);
        end
        
    catch ME
        fprintf('读取传感器7Float型数据失败: %s\n', ME.message);
    end
    
    obj.isReading = false;
end        
        %%
function hardwareZero(obj)
    % 硬件清零 - 清零所有传感器
    fprintf('执行硬件清零...\n');
    
    % 检查串口连接状态
    if obj.isSimulation || isempty(obj.serialObj) || ~isvalid(obj.serialObj)
        fprintf('串口未连接，无法执行硬件清零\n');
        return;
    end
    
    % 临时关闭回调防止干扰
    configureCallback(obj.serialObj, "off");
    
    % 清零前6个传感器
    for i = 1:6
        try
            cmd = obj.buildCorrectZeroCommand(obj.sensorAddresses(i), i);
            % 添加串口有效性检查
            if ~isempty(obj.serialObj) && isvalid(obj.serialObj)
                flush(obj.serialObj);
                write(obj.serialObj, cmd, "uint8");
                fprintf('传感器%d硬件清零命令已发送\n', i);
                pause(0.1); % 增加延时
            else
                fprintf('传感器%d清零失败: 串口无效\n', i);
            end
        catch ME
            fprintf('传感器%d清零失败: %s\n', i, ME.message);
        end
    end
    
    % 清零传感器7（使用专用命令）
    try
        % 传感器7清零命令: 07 10 07 FA 00 02 04 00 00 00 01 85 EC
        cmd7 = uint8([7, 16, 7, 250, 0, 2, 4, 0, 0, 0, 1, 133, 236]);
        
        % 添加串口有效性检查
        if ~isempty(obj.serialObj) && isvalid(obj.serialObj)
            flush(obj.serialObj);
            write(obj.serialObj, cmd7, "uint8");
            fprintf('传感器7硬件清零命令已发送\n');
            pause(0.1); % 增加延时
            
            % 发送参数保存命令
            obj.saveSensor7Parameters();
        else
            fprintf('传感器7清零失败: 串口无效\n');
        end
        
    catch ME
        fprintf('传感器7清零失败: %s\n', ME.message);
    end
    
    % 重新启用回调
    if ~isempty(obj.serialObj) && isvalid(obj.serialObj)
        configureCallback(obj.serialObj, "terminator", @obj.serialDebugCallback);
    end
    
    fprintf('硬件清零完成\n');
end

function saveSensor7Parameters(obj)
    % 保存传感器7的参数
    try
        % 检查串口连接状态
        if obj.isSimulation || isempty(obj.serialObj) || ~isvalid(obj.serialObj)
            fprintf('串口未连接，无法保存传感器7参数\n');
            return;
        end
        
        % 传感器7参数保存命令: 07 10 07 FA 00 02 04 00 00 00 06 C4 2E
        cmd = uint8([7, 16, 7, 250, 0, 2, 4, 0, 0, 0, 6, 196, 46]);
        
        flush(obj.serialObj);
        write(obj.serialObj, cmd, "uint8");
        fprintf('传感器7参数保存命令已发送\n');
        pause(0.1); % 增加延时
        
    catch ME
        fprintf('传感器7参数保存失败: %s\n', ME.message);
    end
end
        
        function cmd = buildCorrectZeroCommand(obj, slaveAddr, channel)
            % 构建正确的清零命令（用于前6个传感器）
            cmd = uint8([...
                slaveAddr, ...                    % 从站地址
                6, ...                            % 功能码: 写单个寄存器
                bitand(bitshift(obj.regAddresses.zeroRange, -8), 255), ... % 寄存器地址高字节
                bitand(obj.regAddresses.zeroRange, 255), ... % 寄存器地址低字节
                0, ...                            % 写入值高字节 (00)
                channel ...                       % 写入值低字节 (通道号)
            ]);
            
            % 计算CRC
            crc = obj.calculateCRC(cmd);
            cmd = [cmd, bitand(crc, 255), bitand(bitshift(crc, -8), 255)];
        end
        
        function softwareCalibration(obj)
            % 简化的软件标定流程
            fprintf('开始软件标定...\n');
            
            % 选择传感器
            [sensorIndex, confirmed] = obj.selectSensor('选择要标定的传感器');
            if ~confirmed, return; end
            
            % 临时关闭回调防止干扰
            if ~obj.isSimulation && ~isempty(obj.serialObj) && isvalid(obj.serialObj)
                configureCallback(obj.serialObj, "off");
            end
            
            % 获取当前读数
            if sensorIndex == 7
                currentValue = obj.readSensor7Float();
            else
                allForces = obj.readAllChannelsFloat(1);
                currentValue = allForces(sensorIndex);
            end
            
            % 重新启用回调
            if ~obj.isSimulation && ~isempty(obj.serialObj) && isvalid(obj.serialObj)
                configureCallback(obj.serialObj, "terminator", @obj.serialDebugCallback);
            end
            
            if isnan(currentValue), return; end
            
            % 使用单个合并的提示字符串
            prompt = sprintf(['传感器 %d 当前读数: %.6f\n\n' ...
                             '请输入已知的标准值:\n' ...
                             '(标定系数 = 标准值 / 当前读数)\n\n' ...
                             '注意: 标定系数不应超过1e10，避免数值溢出'], ...
                             sensorIndex, currentValue);
            dlgtitle = '软件标定';
            dims = [1, 50];  % 1行高，50字符宽
            definput = {num2str(abs(currentValue * 1000), '%.3f')}; % 假设标定后数值在千级范围
            
            answer = inputdlg(prompt, dlgtitle, dims, definput);
            
            if ~isempty(answer)
                try
                    knownValue = str2double(answer{1});
                    currentReading = abs(currentValue);
                    
                    if currentReading == 0
                        msgbox('当前读数为0，请施加重量后再标定', '错误', 'error');
                        return;
                    end
                    
                    % 计算标定系数
                    newFactor = knownValue / currentReading;
                    
                    % 检查标定系数是否过大
                    if abs(newFactor) > 1e10
                        msgbox('标定系数过大，可能导致数值溢出！请检查输入值。', '警告', 'warn');
                        return;
                    end
                    
                    % 检查标定后数值范围
                    expectedMaxValue = currentValue * newFactor;
                    if abs(expectedMaxValue) > 1e15
                        msgbox('标定后数值可能超出安全范围！请检查输入值。', '警告', 'warn');
                        return;
                    end
                    
                    % 应用标定系数
                    obj.calibrationFactors(sensorIndex) = newFactor;
                    
                    fprintf('传感器%d标定完成:\n', sensorIndex);
                    fprintf('  当前读数: %.6f\n', currentValue);
                    fprintf('  标准值: %.3f\n', knownValue);
                    fprintf('  标定系数: %.6f\n', newFactor);
                    fprintf('  验证: %.6f × %.6f = %.3f\n', currentValue, newFactor, currentValue * newFactor);
                    
                    msgbox(sprintf('标定完成!\n新的读数 = 原始读数 × %.6f', newFactor), '成功', 'help');
                    
                catch
                    msgbox('输入参数错误，请检查数字格式', '错误', 'error');
                end
            end
        end
        
        function softwareZero(obj)
            % 软件调零 - 设置当前读数为零点
            fprintf('执行软件调零...\n');
            
            % 选择传感器
            [sensorIndex, confirmed] = obj.selectSensor('选择要调零的传感器');
            if ~confirmed, return; end
            
            % 临时关闭回调防止干扰
            if ~obj.isSimulation && ~isempty(obj.serialObj) && isvalid(obj.serialObj)
                configureCallback(obj.serialObj, "off");
            end
            
            % 获取当前读数
            if sensorIndex == 7
                currentValue = obj.readSensor7Float();
            else
                allForces = obj.readAllChannelsFloat(1);
                currentValue = allForces(sensorIndex);
            end
            
            % 重新启用回调
            if ~obj.isSimulation && ~isempty(obj.serialObj) && isvalid(obj.serialObj)
                configureCallback(obj.serialObj, "terminator", @obj.serialDebugCallback);
            end
            
            if isnan(currentValue), return; end
            
            % 计算零点偏移（让当前值变为0）
            obj.calibrationOffsets(sensorIndex) = -currentValue * obj.calibrationFactors(sensorIndex);
            
            fprintf('传感器%d软件调零完成:\n', sensorIndex);
            fprintf('  原读数: %.6f\n', currentValue);
            fprintf('  零点偏移: %.6f\n', obj.calibrationOffsets(sensorIndex));
            fprintf('  调零后显示: %.6f\n', currentValue * obj.calibrationFactors(sensorIndex) + obj.calibrationOffsets(sensorIndex));
            
            msgbox(sprintf('软件调零完成!\n当前读数已归零'), '成功', 'help');
        end
        
        function [sensorIndex, confirmed] = selectSensor(obj, title)
            % 辅助函数：选择传感器
            sensorList = arrayfun(@(x) sprintf('传感器 %d', x), 1:obj.sensorCount, 'UniformOutput', false);
            [selection, confirmed] = listdlg('ListString', sensorList, ...
                'Name', title, ...
                'SelectionMode', 'single', ...
                'PromptString', '请选择一个传感器:');
            
            if confirmed
                sensorIndex = selection;
            else
                sensorIndex = [];
            end
        end
        
        function toggleAcquisition(obj)
            if obj.isRunning
                obj.stopAcquisition();
            else
                obj.startAcquisition();
            end
        end
        
        function startAcquisition(obj)
            fprintf('开始数据采集...\n');
            obj.isRunning = true;
            obj.startTime = tic;
            
            % 临时关闭回调防止干扰
            if ~obj.isSimulation && ~isempty(obj.serialObj) && isvalid(obj.serialObj)
                configureCallback(obj.serialObj, "off");
            end
            
            obj.displayTimer = timer(...
                'ExecutionMode', 'fixedRate', ...
                'Period', obj.sampleInterval, ...
                'TimerFcn', @(~,~) obj.collectData());
            
            start(obj.displayTimer);
            
            startButton = findobj(obj.mainFigure, 'String', '开始采集');
            set(startButton, 'String', '停止采集');
            
            obj.updateStatusDisplay();
        end
        
        function stopAcquisition(obj)
            fprintf('停止数据采集\n');
            obj.isRunning = false;
            
            if ~isempty(obj.displayTimer) && isvalid(obj.displayTimer)
                stop(obj.displayTimer);
                delete(obj.displayTimer);
                obj.displayTimer = [];
            end
            
            % 重新启用回调
            if ~obj.isSimulation && ~isempty(obj.serialObj) && isvalid(obj.serialObj)
                configureCallback(obj.serialObj, "terminator", @obj.serialDebugCallback);
            end
            
            startButton = findobj(obj.mainFigure, 'String', '停止采集');
            if ~isempty(startButton)
                set(startButton, 'String', '开始采集');
            end
            
            obj.updateStatusDisplay();
        end
        
        function collectData(obj)
            if ~obj.isRunning, return; end
            
            currentTime = toc(obj.startTime);
            forces = NaN(1, obj.sensorCount);
            
            if obj.isSimulation
                % 模拟数据 - 基于实际传感器输出范围
                for i = 1:obj.sensorCount
                    baseValue = -0.1 - 0.2 * sin(currentTime * 0.5 + i * 0.3) + randn() * 0.01;
                    forces(i) = baseValue;
                end
            else
                % 实际数据：原始值 × 标定系数 + 零点偏移
                
                % 读取前6个传感器
                allForces = obj.readAllChannelsFloat(1);
                for i = 1:6
                    if ~isnan(allForces(i))
                        calibratedValue = allForces(i) * obj.calibrationFactors(i) + obj.calibrationOffsets(i);
                        
                        % 检查标定后值是否溢出
                        if abs(calibratedValue) > 1e15
                            fprintf('警告: 通道%d标定后值可能溢出: %.6e\n', i, calibratedValue);
                            forces(i) = NaN;
                        else
                            forces(i) = calibratedValue;
                        end
                    end
                end
                
                % 单独读取传感器7
                sensor7Value = obj.readSensor7Float();
                if ~isnan(sensor7Value)
                    calibratedValue = sensor7Value * obj.calibrationFactors(7) + obj.calibrationOffsets(7);
                    
                    % 检查标定后值是否溢出
                    if abs(calibratedValue) > 1e15
                        fprintf('警告: 传感器7标定后值可能溢出: %.6e\n', calibratedValue);
                        forces(7) = NaN;
                    else
                        forces(7) = calibratedValue;
                    end
                end
            end
            
            obj.storeData(currentTime, forces);
            obj.updateDisplay();
        end
        
        function storeData(obj, currentTime, forces)
            obj.timeBuffer(obj.currentIndex) = currentTime;
            obj.forceBuffer(obj.currentIndex, :) = forces;
            obj.currentIndex = mod(obj.currentIndex, obj.bufferSize) + 1;
            obj.dataCount = min(obj.dataCount + 1, obj.bufferSize);
        end
        
        function updateDisplay(obj)
            if ~obj.isRunning || obj.dataCount == 0
                return;
            end
            
            try
                currentTime = toc(obj.startTime);
                timeStart = max(0, currentTime - obj.displayDuration);
                timeEnd = currentTime;
                
                validIndices = find(obj.timeBuffer > 0 & obj.timeBuffer >= timeStart);
                
                if isempty(validIndices)
                    return;
                end
                
                for i = 1:obj.sensorCount
                    timeData = obj.timeBuffer(validIndices);
                    forceData = obj.forceBuffer(validIndices, i);
                    
                    validData = ~isnan(forceData);
                    if any(validData)
                        plotTime = timeData(validData);
                        plotForce = forceData(validData);
                        
                        set(obj.lineHandles(i), ...
                            'XData', plotTime, ...
                            'YData', plotForce);
                        
                        xlim(obj.axesHandles(i), [timeStart, timeEnd]);
                        
                        if length(plotForce) > 1
                            yMin = min(plotForce);
                            yMax = max(plotForce);
                            margin = (yMax - yMin) * 0.1;
                            if margin == 0
                                margin = abs(yMax) * 0.1;
                                if margin == 0
                                    margin = 1;
                                end
                            end
                            ylim(obj.axesHandles(i), [yMin-margin, yMax+margin]);
                        end
                    end
                end
                
                drawnow limitrate;
                
            catch ME
                fprintf('显示更新错误: %s\n', ME.message);
            end
        end
        
        function updateStatusDisplay(obj)
            dataCountText = findobj(obj.mainFigure, 'Tag', 'dataCountText');
            statusText = findobj(obj.mainFigure, 'Tag', 'statusText');
            connectionText = findobj(obj.mainFigure, 'Tag', 'connectionText');
            
            if ~isempty(dataCountText)
                set(dataCountText, 'String', sprintf('数据点数: %d', obj.dataCount));
            end
            
            if ~isempty(statusText)
                statusStr = '状态: 运行中';
                if ~obj.isRunning
                    statusStr = '状态: 已停止';
                end
                set(statusText, 'String', statusStr);
            end
            
            if ~isempty(connectionText)
                if obj.isSimulation
                    connStr = '连接: 模拟模式';
                elseif ~isempty(obj.serialObj) && isvalid(obj.serialObj)
                    connStr = sprintf('连接: %s (%d bps)', obj.comPort, obj.baudRate);
                else
                    connStr = '连接: 未连接';
                end
                set(connectionText, 'String', connStr);
            end
        end
        
        function clearData(obj)
            fprintf('清空数据缓冲区\n');
            obj.stopAcquisition();
            obj.setupDataBuffers();
            obj.dataCount = 0;
            obj.currentIndex = 1;
            obj.startTime = tic;
            
            for i = 1:obj.sensorCount
                set(obj.lineHandles(i), 'XData', NaN, 'YData', NaN);
            end
            
            obj.updateStatusDisplay();
        end
        
        function saveData(obj)
            if obj.dataCount == 0
                msgbox('没有数据可保存', '警告', 'warn');
                return;
            end
            
            try
                validIndices = obj.timeBuffer > 0;
                timeData = obj.timeBuffer(validIndices);
                forceData = obj.forceBuffer(validIndices, :);
                
                varNames = {'Time'};
                for i = 1:obj.sensorCount
                    varNames{end+1} = sprintf('Sensor_%d', i);
                end
                
                dataTable = array2table([timeData, forceData], ...
                    'VariableNames', varNames);
                
                filename = sprintf('ForceData_%s.csv', datestr(now, 'yyyy-mm-dd_HH-MM-SS'));
                writetable(dataTable, filename);
                
                fprintf('数据已保存到: %s\n', filename);
                msgbox(sprintf('数据已保存到: %s', filename), '成功', 'help');
                
            catch ME
                fprintf('数据保存失败: %s\n', ME.message);
                msgbox('数据保存失败', '错误', 'error');
            end
        end
        
        function closeSystem(obj)
            fprintf('正在关闭系统...\n');
            obj.stopAcquisition();
            
            if ~isempty(obj.serialObj) && isvalid(obj.serialObj)
                delete(obj.serialObj);
            end
            
            if isvalid(obj.mainFigure)
                delete(obj.mainFigure);
            end
            
            fprintf('系统已关闭\n');
        end
        
        function crc = calculateCRC(~, data)
            % 计算Modbus CRC16校验
            crc = uint16(65535);
            for i = 1:length(data)
                crc = bitxor(crc, uint16(data(i)));
                for j = 1:8
                    if bitand(crc, 1)
                        crc = bitxor(bitshift(crc, -1), uint16(40961));
                    else
                        crc = bitshift(crc, -1);
                    end
                end
            end
        end
    end
end

% 启动函数
function startForceMonitor(comPort, baudRate)
    if nargin < 1
        comPort = 'COM7';
    end
    if nargin < 2
        baudRate = 19200; % 出厂默认19200
    end
    
    monitor = RS485ForceMonitor(comPort, baudRate);
    assignin('base', 'forceMonitor', monitor);
    
    fprintf('力传感器监测系统已启动\n');
    fprintf('端口: %s, 波特率: %d\n', comPort, baudRate);
    fprintf('使用说明:\n');
    fprintf('1. 首先点击"测试通信"验证连接\n');
    fprintf('2. 点击"开始采集"开始数据采集\n');
    fprintf('3. 使用"硬件清零"进行传感器硬件清零\n');
    fprintf('4. 使用"软件标定"和"软件调零"进行软件校准\n');
    fprintf('在命令行中输入 "forceMonitor" 来访问监控器对象\n');
end