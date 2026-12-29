% Rotina chamada para poder rodar a simulação. 
% Carrega parâmetros de simulação e parâmetros do MPC

%% =============================================================================
% Carrega dados gerais para a área de trabalho (usado na simulação em MA)
CarregaDados

%% =============================================================================
% MPC herda alguns dados do processo (para ter seus próprios parâmetros)
MyMPC.Ts = P.Ts;          % Tempo de amostragem (SampleTime) para simular modelo
MyMPC.Modelo = P.Modelo;  % Informações do modelo dinâmico que representa o processo
MyMPC.Inicializa = P.Inicializa; % Inicialização da condição de regime (estados X e entradas U)
MyMPC.Debug = P.Debug;    % (1/0) Flag para permitir/inibir mensagens de Debug

% Método de integração usado pelo preditor do MPC
MyMPC.Modelo.MetodoIntegracao = P.MetodoIntegracao;  

%% =============================================================================
% Função que representa a dinâmica do preditor usado pelo MPC
% Usaremos como modelo preditor o mesmo modelo dinâmico da planta
MyMPC.Modelo.ModeloPreditor = P.Modelo.ModeloDinamico; 

%% =============================================================================
% Parâmetros de sintonia do Controlador MPC
MyMPC.Sintonia.Hp = 100;    % Horizonte de predição
MyMPC.Sintonia.Hc =  20;    % Horizonte de controle

% Saidas: as quatro posições nos eixos dos mancais [ X1  X2  Y1  Y2 ]
MyMPC.Sintonia.Qy = diag([1 1 1 1]);

% Ações de controle [ Om  iX1  iX2  iY1  iY2 ]. Om não entra no custo.
% Os pesos de controle são pequenos de propósito: a órbita de desbalanceamento
% vale ~3 um contra um Ymax de 9e-4 m, então y_custo^2 fica na casa de 1e-5.
% Pesos da ordem da unidade tornariam a inação mais barata que a correção
MyMPC.Sintonia.Qu = diag([0  1e-6  1e-6  1e-6  1e-6]);
MyMPC.Sintonia.R  = diag([0  1e-5  1e-5  1e-5  1e-5]);

% Semente do palpite inicial das ações de controle. Necessária porque a força
% do mancal é quadrática na corrente: dF/di se anula em i = 0 e o solver ficaria
% preso na origem. Não altera a planta, só o ponto de partida da otimização
MyMPC.Sintonia.SementeU = [0; 1e-4; 1e-4; 1e-4; 1e-4];

%% =============================================================================
% Restrições fixas para as ações de controle [ Om  iX1  iX2  iY1  iY2 ]
% Com |ic| <= i0 as duas bobinas de cada eixo ficam na faixa [0, 2*i0] e
% nenhuma delas inverte o sentido da corrente
Om_max = 300;            % rad/s, maior rotação prevista. Usado na normalização
i_max  = 0.02;              % A, corrente máxima do amplificador
di_max = 0.002;            % A por passo, limite de taxa imposto por V/L*Ts

% A rotação aparece como ação de controle apenas por conveniência de estrutura:
% dUmax(1) = 0 a mantém presa em Uk0(1) por todo o horizonte, e o valor real
% chega pelo terceiro pino do bloco MPC
MyMPC.Restricoes.Umax = [ Om_max   i_max  i_max  i_max  i_max];
MyMPC.Restricoes.Umin = [-Om_max  -i_max -i_max -i_max -i_max];
MyMPC.Restricoes.dUmax= [ 0        di_max di_max di_max di_max];

%% =============================================================================
% Restrições fixas dos estados [ X1 X2 Y1 Y2  Vx1 Vx2 Vy1 Vy2  Gamma ]
q_lim = 0.9*P.Params.s0;  % Margem de 10% sobre o entreferro nominal
v_lim = 1.0;              % m/s, folga ampla para as velocidades

% A fase Gamma cresce sem limite: não pode ser restringida. Ela também não
% entra na Matriz_h, então não aparece na normalização das saidas
MyMPC.Restricoes.Xmin = [-q_lim -q_lim -q_lim -q_lim  -v_lim -v_lim -v_lim -v_lim  -inf];
MyMPC.Restricoes.Xmax = [ q_lim  q_lim  q_lim  q_lim   v_lim  v_lim  v_lim  v_lim   inf];

%% =============================================================================
% Setpoint das saidas: manter o rotor centrado nos quatro eixos
MyMPC.Inicializa.Ysp = zeros(P.Modelo.ny,1);

%% =============================================================================
% Carrega configurações específicas do Solver (parâmetros usados pelo IPOPT)
MySolverOptions = ConfiguraSolver();

%% =============================================================================
disp('Configurações e parâmetros do controlador MPC foram carregados para a área de trabalho')
clearvars -except P MyMPC MySolverOptions
%% =============================================================================
%% ====================   FIM DO PROGRAMA PRINCIPAL ============================
%% =============================================================================
function options = ConfiguraSolver()
% Configurações que serão passadas para o Solver utilizado pelo MPC
    % Detalhes em https://coin-or.github.io/Ipopt/OPTIONS.html
    options=struct;
    options.print_time= 0;             
    options.ipopt.print_level=0;
    options.verbose = 0;
    options.ipopt.timing_statistics ='yes';
    options.ipopt.mumps_print_level = 4;        
    options.ipopt.print_info_string= 'yes';

    % Tolerâncias afrouxadas em relação ao padrão. O período de amostragem é
    % de 1 ms e o solver precisa caber nele
    options.ipopt.tol = 1e-6;                     % Default = 1e-8
    options.ipopt.acceptable_tol = 1e-4;          % Default = 1e-6
    options.ipopt.max_iter = 50;                  % Limita o pior caso por ciclo
end
%% =============================================================================