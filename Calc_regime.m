function fcn_Condicao_de_Regime = Calc_regime()
    % Função criada para calcular a condição de regime, para
% valores de entrada pré-estabelecidos
% Espelha o mancal do FessMA: bobinas unidirecionais, sem polarização
% Importa a biblioteca para definição de expressões matemáticas simbólicas no CasADi
    import casadi.*
% Define variáveis simbólicas que serão usadas pela função
    Om  = SX.sym('Om');   % Velocidade de rotação do rotor
    iX1 = SX.sym('iX1');  % Corrente de controle do mancal 1, plano x
    iX2 = SX.sym('iX2');  % Corrente de controle do mancal 2, plano x
    iY1 = SX.sym('iY1');  % Corrente de controle do mancal 1, plano y
    iY2 = SX.sym('iY2');  % Corrente de controle do mancal 2, plano y
    K   = SX.sym('K');    % Rigidez passiva do mancal
    Kf  = SX.sym('Kf');   % Constante de força do mancal ativo
    s0  = SX.sym('s0');   % Entreferro nominal do mancal ativo
    Entradas = [Om; iX1; iX2; iY1; iY2; K; Kf; s0]; % Dados de entradas da função
% Incógnitas do equilíbrio: as quatro posições nos eixos dos mancais
    X1b = SX.sym('X1b');  % X1 em regime
    X2b = SX.sym('X2b');  % X2 em regime
    Y1b = SX.sym('Y1b');  % Y1 em regime
    Y2b = SX.sym('Y2b');  % Y2 em regime
    Posicoes = [X1b; X2b; Y1b; Y2b];
% Em regime as velocidades são nulas, o que anula o termo giroscópico. Como a
% matriz de massa é inversível, anular as acelerações equivale a anular as
% forças em cada plano de mancal. Sobram quatro equações escalares desacopladas
    Residuo = [-K*X1b + Kf*(fmax(iX1,0)^2/(s0 - X1b)^2 - fmax(-iX1,0)^2/(s0 + X1b)^2); ...
               -K*X2b + Kf*(fmax(iX2,0)^2/(s0 - X2b)^2 - fmax(-iX2,0)^2/(s0 + X2b)^2); ...
               -K*Y1b + Kf*(fmax(iY1,0)^2/(s0 - Y1b)^2 - fmax(-iY1,0)^2/(s0 + Y1b)^2); ...
               -K*Y2b + Kf*(fmax(iY2,0)^2/(s0 - Y2b)^2 - fmax(-iY2,0)^2/(s0 + Y2b)^2)];
% A força do mancal ativo é quadrática na corrente e o entreferro entra ao
% cubo, então o equilíbrio não tem forma fechada. Resolve por Newton
    Balanco = Function('Balanco',{Posicoes, Entradas},{Residuo});
    Newton  = rootfinder('Newton','newton',Balanco);
% Equacoes que definem o cálculo desejado
    Equacoes = [Newton(SX.zeros(4,1), Entradas); ...  % Posições em regime
                SX.zeros(4,1); ...                    % Velocidades em regime
                0];                                   % Fase acumulada inicial
% Função que fornece as condições de regime para entradas constantes
    fcn_Condicao_de_Regime = Function('CondicaoRegime',{Entradas},{Equacoes});
end