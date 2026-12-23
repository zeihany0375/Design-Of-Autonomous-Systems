function s = readFlatYaml(file)
%READFLATYAML Read a flat "key: value  # comment" YAML file into a struct.
%   s = readFlatYaml(file) returns one numeric field per key. "null" becomes NaN.
%   Only the flat format of robot_params.yaml is supported (no nesting, no lists).
txt = splitlines(fileread(file));
s = struct();
for i = 1:numel(txt)
    line = strtrim(regexprep(txt{i}, '#.*$', ''));   % comments explain, they are not data
    if isempty(line), continue; end
    tok = regexp(line, '^(\w+)\s*:\s*(\S+)$', 'tokens', 'once');
    if isempty(tok), error('readFlatYaml:format', '%s line %d is not "key: value": %s', file, i, line); end
    if strcmpi(tok{2}, 'null'), s.(tok{1}) = NaN; else, s.(tok{1}) = str2double(tok{2}); end
end
end
