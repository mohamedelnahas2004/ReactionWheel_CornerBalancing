function p = initializeParameters(overrides)
% INITIALIZEPARAMETERS Load defaults and optionally apply nested overrides.
p = defaultParameters();
if nargin > 0 && ~isempty(overrides)
    p = mergeStruct(p,overrides);
end
validateParameters(p);
end

function out = mergeStruct(base,over)
out = base;
f = fieldnames(over);
for k=1:numel(f)
    name=f{k};
    if isstruct(over.(name)) && isfield(base,name) && isstruct(base.(name))
        out.(name)=mergeStruct(base.(name),over.(name));
    else
        out.(name)=over.(name);
    end
end
end
