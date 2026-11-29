function runObserver()
    PORT = "COM7";
    BAUD = 115200;
    FMT_LEN = 60;   % payload = Pkt entier, octet "type" inclus

    s = serialport(PORT, BAUD);
    cleanupObj = onCleanup(@() clear('s')); %#ok<NASGU>
    flush(s);

    monitorFig = uifigure('Name', 'UART Terminal & Data Observer', ...
        'Position', [150, 150, 850, 550], 'Color', [0.15, 0.15, 0.15]);

    layout = uigridlayout(monitorFig, [2, 1]);
    layout.RowHeight = {'1x', 60};
    layout.BackgroundColor = [0.15, 0.15, 0.15];

    logArea = uitextarea(layout, 'Editable', 'off', 'BackgroundColor', 'black', ...
        'FontColor', 'green', 'FontName', 'FixedWidth', 'FontSize', 12);
    logArea.Layout.Row = 1;

    bottomGrid = uigridlayout(layout, [1, 3]);
    bottomGrid.ColumnWidth = {200, 120, 120};
    bottomGrid.BackgroundColor = [0.15, 0.15, 0.15];
    bottomGrid.Layout.Row = 2;

    modeBtn = uibutton(bottomGrid, 'state', ...
        'Text', 'Mode: Hexadecimal', ...
        'ValueChangedFcn', @(btn, ~) updateModeText(btn), ...
        'BackgroundColor', [0.2, 0.4, 0.7], ...
        'FontColor', 'white', 'FontSize', 12);
    modeBtn.Layout.Column = 1;

    btnClear = uibutton(bottomGrid, 'Text', 'Clear Terminal', ...
        'ButtonPushedFcn', @(~,~) set(logArea, 'Value', {''}));
    btnClear.Layout.Column = 2;
    btnClear.BackgroundColor = [0.7, 0.3, 0.3];
    btnClear.FontColor = 'white';

    BackButton = uibutton(bottomGrid, 'push', ...
        'Text', 'Retour', ...
        'ButtonPushedFcn', @(~,~) BackButtonFunc(monitorFig), ...
        'BackgroundColor', [0.2, 0.4, 0.5], ...
        'FontColor', 'white', 'FontSize', 12);
    BackButton.Layout.Column = 3;

    buf = uint8([]);

    while ishandle(monitorFig)
        n = s.NumBytesAvailable;
        newLines = {};

        if n > 0
            newBytes = read(s, n, "uint8");

            if ~modeBtn.Value
                % ---------- Mode hexadécimal : octets bruts ----------
                buf = uint8([]);
                newLines{end+1, 1} = char(strjoin(upper(string(dec2hex(newBytes, 2))), ' ')); %#ok<AGROW>
            else
                % ---------- Mode formaté : trames + lignes console ----------
                buf = [buf, newBytes]; %#ok<AGROW>

                while ~isempty(buf)
                    if buf(1) == 170                         % 0xAA : début de trame télémétrie
                        if numel(buf) < 3, break, end
                        if buf(2) ~= 85, buf = buf(2:end); continue, end

                        len = double(buf(3));
                        if len ~= FMT_LEN, buf = buf(3:end); continue, end
                        if numel(buf) < 4 + len, break, end  % trame pas encore complète

                        pl = buf(4:3+len);
                        cs = uint8(0);
                        for b = pl, cs = bitxor(cs, b); end
                        if cs ~= buf(4+len), buf = buf(3:end); continue, end

                        buf = buf(5+len:end);

                        % --- Décodage (pl(1) = type) ---
                        droneId = double(pl(2));
                        t  = double(typecast(pl(3:6), 'uint32')) / 1000.0;

                        d1 = double(typecast(pl(7:10),  'single'));
                        d2 = double(typecast(pl(11:14), 'single'));
                        d3 = double(typecast(pl(15:18), 'single'));

                        roll  = double(typecast(pl(19:22), 'single'));
                        pitch = double(typecast(pl(23:26), 'single'));
                        yaw   = double(typecast(pl(27:30), 'single'));

                        lat        = double(typecast(pl(31:34), 'int32')) / 1e7;
                        lon        = double(typecast(pl(35:38), 'int32')) / 1e7;
                        alt        = double(typecast(pl(39:42), 'int32')) / 1000.0;
                        fix_type   = double(pl(43));
                        satellites = double(pl(44));

                        vx = double(typecast(pl(45:48), 'single'));
                        vy = double(typecast(pl(49:52), 'single'));
                        vz = double(typecast(pl(53:56), 'single'));

                        z  = double(typecast(pl(57:60), 'single'));

                        newLines{end+1, 1} = sprintf(['[Drone %d] t:%.3fs | d:(%.2f, %.2f, %.2f) | ' ...
                            'GPS(Lat:%.5f, Lon:%.5f, Alt:%.1fm, Fix:%d, Sats:%d) | ' ...
                            'Att(R:%.1f, P:%.1f, Y:%.1f deg) | ' ...
                            'Vit(%.2f, %.2f, %.2f m/s) | Z:%.1fm'], ...
                            droneId, t, d1, d2, d3, lat, lon, alt, fix_type, satellites, ...
                            rad2deg(roll), rad2deg(pitch), rad2deg(yaw), vx, vy, vz, z); %#ok<AGROW>

                    elseif buf(1) == 91                      % '[' : ligne console "[drone N] ..."
                        k = find(buf == 10, 1);              % cherche le \n
                        if isempty(k)
                            if numel(buf) > 300, buf = buf(2:end); continue, end
                            break                            % ligne pas encore complète
                        end
                        txt = char(buf(1:k-1));
                        txt = strtrim(txt);
                        buf = buf(k+1:end);
                        newLines{end+1, 1} = ['[CONSOLE] ' txt]; %#ok<AGROW>

                    else
                        buf = buf(2:end);                    % octet inconnu : resynchronisation
                    end
                end

                if numel(buf) > 2000, buf = buf(end-999:end); end
            end
        end

        if ~isempty(newLines) && ishandle(monitorFig)
            currentVal = logArea.Value;
            if isempty(currentVal), currentVal = {''}; end
            currentVal = [currentVal; newLines];
            if numel(currentVal) > 150
                currentVal = currentVal(end-120:end);
            end
            logArea.Value = currentVal;
            scroll(logArea, 'bottom');
        end

        drawnow limitrate;
    end
end

function updateModeText(btn)
    if btn.Value
        btn.Text = 'Mode: Formatted Data';
        btn.BackgroundColor = [0.2, 0.6, 0.3];
    else
        btn.Text = 'Mode: Hexadecimal';
        btn.BackgroundColor = [0.2, 0.4, 0.7];
    end
end

function BackButtonFunc(MonitorFig)
    close(MonitorFig);
    mainMenu();
end