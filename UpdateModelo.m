function NewX = UpdateModelo(Ts, X, U, ModeloDinamico, MetodoIntegracao)
    % Avança um passo de amostragem no sistema dinâmico X' = f(X,U)
% Recebe como parâmetros:
% Ts               : tempo de amostragem
% X                : vetor de estados no instante atual
% U                : vetor de entradas, mantido constante durante o passo
% ModeloDinamico   : função f(X,U), simbólica CasADi ou handle numérico
% MetodoIntegracao : 1 = Euler, 2 = Heun, 4 = Runge-Kutta de 4a ordem
    %% ====================================================================
% O Cria_solver chama esta função com quatro argumentos, sem indicar o método.
% Nesse caso vale o padrão do documento: Euler
    if nargin < 5 || isempty(MetodoIntegracao)
        MetodoIntegracao = 1;
    end
    %% ====================================================================
% As entradas ficam em retentor de ordem zero ao longo do passo, que é o
% comportamento correto para um bloco de tempo discreto
    switch MetodoIntegracao
        %% ================================================================
        case 1  % Euler explícito
            k1 = ModeloDinamico(X, U);
            NewX = X + Ts*k1;
        %% ================================================================
        case 2  % Heun (Runge-Kutta de 2a ordem)
            k1 = ModeloDinamico(X, U);
            k2 = ModeloDinamico(X + Ts*k1, U);
            NewX = X + (Ts/2)*(k1 + k2);
        %% ================================================================
        case 4  % Runge-Kutta de 4a ordem
            k1 = ModeloDinamico(X, U);
            k2 = ModeloDinamico(X + (Ts/2)*k1, U);
            k3 = ModeloDinamico(X + (Ts/2)*k2, U);
            k4 = ModeloDinamico(X + Ts*k3, U);
            NewX = X + (Ts/6)*(k1 + 2*k2 + 2*k3 + k4);
        %% ================================================================
        otherwise
            error("MetodoIntegracao = %d não reconhecido. Use 1, 2 ou 4.", ...
                  MetodoIntegracao);
    end
end