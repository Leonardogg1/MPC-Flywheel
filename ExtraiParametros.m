function Param = ExtraiParametros(Vetor, Indice, Nomes)
    % Fatia um vetor em trechos consecutivos e devolve uma struct nomeada
% Vetor  : vetor coluna. Numérico (double) ou simbólico (casadi.SX)
% Indice : comprimento de cada trecho, na ordem em que aparecem
% Nomes  : cell com o nome de cada trecho
    if numel(Indice) ~= numel(Nomes)
        error("ExtraiParametros: %d comprimentos para %d nomes.", numel(Indice), numel(Nomes));
    end
    if size(Vetor,1) ~= sum(Indice)
        error("ExtraiParametros: vetor com %d linhas, esperado %d.", size(Vetor,1), sum(Indice));
    end
    Param = struct;
    Inicio = 1;
    for k = 1:numel(Indice)
        Fim = Inicio + Indice(k) - 1;
        Param.(Nomes{k}) = Vetor(Inicio:Fim);
        Inicio = Fim + 1;
    end
end