function [rules,ruleNames,labels] = fuzzyRuleBase()
% FUZZYRULEBASE Explicit 7x7 Mamdani rule matrix.
% Rows: E = NB..PB; columns: D = NB..PB; entries: U = NB..PB.
% Positive output requests positive motor torque, opposing positive body fall.
labels={'NB','NM','NS','ZE','PS','PM','PB'};
rules=zeros(7,7);
for i=1:7
    for j=1:7
        % Derivative action is stronger than proportional action to provide damping/braking.
        outIndex=round(4 + 0.65*(i-4) + 1.50*(j-4));
        rules(i,j)=min(7,max(1,outIndex));
    end
end
ruleNames=cell(49,1); n=0;
for i=1:7
    for j=1:7
        n=n+1;
        ruleNames{n}=sprintf('IF E is %s AND D is %s THEN U is %s', ...
            labels{i},labels{j},labels{rules(i,j)});
    end
end
end
