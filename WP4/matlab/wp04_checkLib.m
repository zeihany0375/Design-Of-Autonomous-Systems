function ok = wp04_checkLib()
%WP04_CHECKLIB Check that the wp04_lib functions are verbatim copies of the MATLAB reference.
%   Reference = WP04_Simple/amrSim.m when it exists; otherwise WP04_Simple/ControllerTest.m
%   (amrSim.m is missing from the repository, see WP04_PLAN.md). Code lines are compared with
%   comments and blank lines removed. Fails (error) if a function found in the reference differs.
here = fileparts(mfilename('fullpath'));
refDir = fullfile(here, '..', 'WP04_Simple', 'WP04_Simple');
ref = fullfile(refDir, 'amrSim.m');
if ~isfile(ref), ref = fullfile(refDir, 'ControllerTest.m'); end
[~, refName] = fileparts(ref);
refFuncs = splitFunctions(fileread(ref));
libFiles = dir(fullfile(here, 'wp04_lib', '*.m'));
fprintf('\nReference: %s.m\n%-18s %-20s %s\n', refName, 'function', 'in reference', 'result');
ok = true;
for i = 1:numel(libFiles)
    [~, name] = fileparts(libFiles(i).name);
    lib = splitFunctions(fileread(fullfile(libFiles(i).folder, libFiles(i).name)));
    if ~isKey(refFuncs, name)
        fprintf('%-18s %-20s %s\n', name, 'no', 'not checked (WP04 reconstruction)');
    elseif strcmp(refFuncs(name), lib(name))
        fprintf('%-18s %-20s %s\n', name, 'yes', 'PASS (identical code)');
    else
        fprintf('%-18s %-20s %s\n', name, 'yes', 'FAIL (code differs)');  ok = false;
    end
end
if ~ok, error('wp04_checkLib:differs', 'Some wp04_lib functions differ from %s.m: copy them again.', refName); end
end

function m = splitFunctions(txt)
% Map function name -> normalised code (comments, blank lines and indentation removed).
m = containers.Map();
lines = splitlines(txt);  name = '';  body = {};
for i = 1:numel(lines)
    code = strtrim(regexprep(lines{i}, '%.*$', ''));
    tok = regexp(code, '^function\s+(?:\[?[\w,\s]*\]?\s*=\s*)?(\w+)', 'tokens', 'once');
    if ~isempty(tok)
        if ~isempty(name), m(name) = strjoin(body, newline); end
        name = tok{1};  body = {code};
    elseif ~isempty(name) && ~isempty(code)
        body{end+1} = regexprep(code, '\s+', ' '); %#ok<AGROW>
    end
end
if ~isempty(name), m(name) = strjoin(body, newline); end
end
