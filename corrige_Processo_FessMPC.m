function corrige_Processo_FessMPC()
% Remove a reconstrução de velocidade por diferença finita do subsistema
% "Processo FESS" e liga os nove estados do block_Processo direto no Mux1.
%
% Motivo: (q[k]-q[k-1])/Ts devolve exatamente V[k-1], então o MPC recebia as
% velocidades atrasadas em uma amostra. A fase também era refeita por um
% integrador discreto, por Euler, enquanto a planta integra por RK4.
%
% Rodar com:  clear classes; corrige_Processo_FessMPC
% ("clear classes" faz o Simulink enxergar as 9 saídas novas do block_Processo)
%
% Antes:  MATLAB System (4 saídas) -> Atraso_*/Dif_*/Taxa_* -> Mux1(5:8)
%         Demux(Om) -> Fase -> Mux1(9)
% Depois: MATLAB System (9 saídas) -> Mux1(1:9)
%         saídas 1..4 continuam também nos Goto1..Goto4 dos scopes

    proj = fileparts(mfilename('fullpath'));
    cd(proj);
    modelo = 'FessMPC';
    sub = [modelo '/Processo FESS'];
    ms  = [sub '/MATLAB System'];

    if bdIsLoaded(modelo)
        close_system(modelo, 0);
    end
    load_system(modelo);

    % Força o bloco a reler a classe e assumir o novo número de portas
    set_param(ms, 'System', 'block_Processo');
    ph = get_param(ms, 'PortHandles');
    if numel(ph.Outport) ~= 9
        close_system(modelo, 0);
        error(['O bloco block_Processo ainda mostra %d saídas. ' ...
               'Rode "clear classes" antes deste script.'], numel(ph.Outport));
    end

    % Apaga todas as linhas do subsistema e religa só o que fica
    linhas = find_system(sub, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
    delete_line(linhas);

    eixos = {'X1', 'X2', 'Y1', 'Y2'};
    apagar = [strcat('Atraso_', eixos), strcat('Dif_', eixos), ...
              strcat('Taxa_', eixos), {'Fase'}];
    for k = 1:numel(apagar)
        delete_block([sub '/' apagar{k}]);
    end

    rota = {'autorouting', 'smart'};
    add_line(sub, 'U/1', 'Demux/1', rota{:});
    for k = 1:5
        add_line(sub, sprintf('Demux/%d', k), sprintf('MATLAB System/%d', k), rota{:});
    end
    for k = 1:9
        add_line(sub, sprintf('MATLAB System/%d', k), sprintf('Mux1/%d', k), rota{:});
    end
    for k = 1:4
        add_line(sub, sprintf('MATLAB System/%d', k), sprintf('Goto%d/1', k), rota{:});
    end
    add_line(sub, 'Mux1/1', 'Medicoes do Processo (X)/1', rota{:});

    % Conferências
    ud = find_system(modelo, 'LookUnderMasks', 'all', 'BlockType', 'UnitDelay');
    assert(isempty(ud), 'Ainda há UnitDelay no modelo.');
    assert(strcmp(get_param([sub '/Mux1'], 'Inputs'), '9'), 'Mux1 não tem 9 entradas.');

    blocos = find_system(sub, 'SearchDepth', 1, 'Type', 'block');
    for k = 2:numel(blocos)
        ph = get_param(blocos{k}, 'PortHandles');
        portas = [ph.Inport, ph.Outport];
        for p = portas
            if get_param(p, 'Line') == -1
                error('Porta solta em %s', blocos{k});
            end
        end
    end

    save_system(modelo);
    fprintf('FessMPC salvo: Processo FESS publica os 9 estados direto no Mux1.\n');
    fprintf('UnitDelay restantes: %d | Mux1 Inputs = %s\n', numel(ud), ...
            get_param([sub '/Mux1'], 'Inputs'));
end
