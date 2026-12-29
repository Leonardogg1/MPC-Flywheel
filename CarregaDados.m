clc                       % Limpa a área de trabalho
close all                 % Fecha figuras eventualmente abertas
clear                     % Limpa variáveis definidas na área de trabalho

%% ====================================================
P = struct;               % Cria estrutura para guardar parâmetros

P.Debug = 1;              % (1/0) Habilita mostrar na tela informações de debug

P.MetodoIntegracao = 4;   % Método de integração (4 = RungeKutta de 4a ordem - ver UpdateModelo.m)
P.Ts = 0.001;               % Definição do Tempo de Amostragem (SampleTime)

%% ====================================================
% Parametros do processo (rotor sobre dois mancais)
P.Params.m = 100;           % Massa do rotor
P.Params.e = 3e-6;           % Erro de eccentricidade
P.Params.Id = 1.0;           % Momento Diametral
P.Params.Ip = 0.05;           % Momento Polar
P.Params.K = 1000;           % Rigidez do Mancal
P.Params.C = 1;           % Amortecimento do Mancal
P.Params.L = 5;           % Distância do Centro de Massa aos Mancais 
P.Params.Kf = 1.26e-5;   % Constante de força do mancal ativo (f = Kf*i^2/s^2)
P.Params.s0 = 1e-3;         % Entreferro nominal do mancal ativo

%% ====================================================
% Restrições operacionais propostas para o exemplo
P.Params.x_min = -1;       % Restrições de posição mínima de operação
P.Params.x_max = 1;       % Restrições de posição máxima de operação
P.Params.y_min = -1;      % Restrições de posição mínima de operação
P.Params.y_max = 1;      % Restrições de posição máxima de operação

%% ====================================================
% Valores inciais de operação nas entradas do processo
% Usaremos para calcular a condição inicial de regime

% Inicialização das entradas U = [ Om  iX1  iX2  iY1  iY2 ]
% O vetor precisa ter as nu entradas: o MPC monta a condição inicial das
% ações de controle com repmat(UIni,Hp,1)
P.Inicializa.UIni = [0; zeros(4,1)];         % Rotação e correntes iniciais
P.Inicializa.IIni = P.Inicializa.UIni(2:5);  % Fatia só com as quatro correntes

%% ====================================================
% Observando as equações 3 e 4 do Documento, para valores de entrada conhecidos
% o sistema inicializará em condição de regime. Neste caso, fazendo as contas e 
% convertendo nomes de variáveis, só para facilitar clareza nas equações
[Om, Icoil] = deal(P.Inicializa.UIni(1), P.Inicializa.IIni);
K  = P.Params.K;   % Rigidez passiva do mancal
Kf = P.Params.Kf;  % Constante de força do mancal ativo
s0 = P.Params.s0;  % Entreferro nominal do mancal ativo

% Chama a função simbólica criada para calcular a condição de regime
P.Modelo.fcn_Condicao_de_Regime = Calc_regime(); % Guarda na estrutura do modelo
Entradas = [Om; Icoil; K; Kf; s0]; % Define as entradas da função
P.Inicializa.XIni = full(P.Modelo.fcn_Condicao_de_Regime(Entradas));

if erro_inicializacao(P)
    disp("Inicialização XIni incompatível com os limites Xmin e Xmax definidos")
    return
end
%% ====================================================
% Modelo dinâmico que representa as equações diferencias já na forma
% simbólica CasADi
[ModeloDinamico, nx, nu] = DefineModelo(P.Params.m, P.Params.e, P.Params.Id, ...
                                        P.Params.Ip, P.Params.K, P.Params.C, ...
                                        P.Params.L, P.Params.Kf, P.Params.s0);
P.Modelo.ModeloDinamico = ModeloDinamico;
P.Modelo.nx = nx;
P.Modelo.nu = nu;

% Confere a dimensão das entradas, que o MPC replica ao longo do horizonte
if numel(P.Inicializa.UIni) ~= nu
    error("P.Inicializa.UIni tem %d elementos, esperado nu = %d.", ...
          numel(P.Inicializa.UIni), nu);
end

% Define a Matriz h que permite calcular a saida do sistema não linear y = h(x)
Matriz_h = [eye(4) zeros(4,5)];  % Saidas = posições nos quatro eixos dos mancais

% Extrai a dimensão das saidas (ny)
P.Modelo.ny = height(Matriz_h*ones(nx,1));

% Armazena Matriz_h como parâmetro 
P.Modelo.Matriz_h = Matriz_h;  % 

%% ====================================================
% Limpa variáveis para não deixar resíduos na área de trabalho
clearvars -except P

%% =============================================================================
%% =================    FIM DO PROGRAMA PRINCIPAL   ============================
%% =============================================================================
function erro = erro_inicializacao(P)
    % Rotina para conferir inicialização dos estados dentro dos limites
    % pré-estabelecidos entre Xmin e Xmax
    % 
    % Condição inicial = sem erro
    erro = 0;

    % Avalia condição inicial das posições no plano x em relação ao min/máx configurado
    x_ini = P.Inicializa.XIni(1:2);
    if any(x_ini < P.Params.x_min) || any(x_ini > P.Params.x_max)
        disp("Verifique a inicialização das posições no plano x e as condições min/max configuradas")
        erro = 1; % Seta condição de erro
    end

    % Avalia condição inicial das posições no plano y em relação ao min/máx configurado
    y_ini = P.Inicializa.XIni(3:4);
    if any(y_ini < P.Params.y_min) || any(y_ini > P.Params.y_max)
        disp("Verifique a inicialização das posições no plano y e as condições min/max configuradas")
        erro = 1; % Seta condição de erro
    end
end