function ok = checkSetup()
% CHECKSETUP  Check (and fix where it can) everything fly needs.
%
%   In the MATLAB command window, from the project folder:
%       addpath tools; checkSetup
%
%   Or from a Windows terminal (Start -> cmd), from the project folder:
%       "C:\Program Files\MATLAB\R2026b\bin\matlab.exe" -batch "addpath tools; checkSetup"
%
% Checks the MATLAB release and toolboxes, points MATLAB at Python and Java
% if they are installed but not configured, tests the keyboard helper and
% compiles the model. Run by setup.bat; safe to run any time.

root = fileparts(fileparts(mfilename('fullpath')));
ok = true;
fprintf('\n--- drone-cad-to-flight setup check ---\n');

% ---------------------------------------------------------- MATLAB
if isMATLABReleaseOlderThan("R2026b")
    report(false, sprintf('MATLAB %s: need R2026b or newer (the model is saved in R2026b)', ...
        version('-release')));
else
    report(true, ['MATLAB R' version('-release')]);
end

% -------------------------------------------------------- toolboxes
v = ver;
have = {v.Name};
need = {'Simulink', 'Simscape', 'Simscape Multibody', 'Simscape Driveline'};
for k = 1:numel(need)
    report(any(strcmp(have, need{k})), need{k});
end

% ------------------------------------------------------------- Java
if usejava('jvm')
    report(true, ['Java ' char(java.lang.System.getProperty('java.version'))]);
else
    jdk = dir('C:\Program Files\Eclipse Adoptium\jdk-21*');
    if ~isempty(jdk)
        p = fullfile(jdk(1).folder, jdk(1).name);
        try
            jenv(p);
            fprintf('  [FIX ] Java set to %s - restart MATLAB to use it\n', p);
        catch ME
            fprintf('  [WARN] Java found at %s but could not be set (%s).\n', p, ME.message);
            fprintf('         In MATLAB run:  jenv("%s")  and restart MATLAB\n', p);
        end
    else
        fprintf('  [WARN] No Java. Run setup.bat (installs Temurin 21); some MATLAB features need it.\n');
    end
end

% ----------------------------------------------------------- Python
pe = pyenv;
if strlength(pe.Version) == 0
    cands = [ ...
        dir(fullfile(getenv('LOCALAPPDATA'), 'Programs', 'Python', 'Python31*', 'python.exe')); ...
        dir('C:\Program Files\Python31*\python.exe'); ...
        dir('C:\ProgramData\MATLAB\SupportPackages\*\3P.instrset\python3*.instrset\win64\python3*\bin\python.exe')];
    if ~isempty(cands)
        exe = fullfile(cands(end).folder, cands(end).name);
        try
            pe = pyenv('Version', exe);
            fprintf('  [FIX ] MATLAB now uses Python %s\n', exe);
        catch ME
            fprintf('  [WARN] could not use %s: %s\n', exe, ME.message);
        end
    end
end
if strlength(pe.Version) == 0
    report(false, 'Python: none found. Run setup.bat (installs Python 3.13 from python.org)');
else
    report(true, sprintf('Python %s (%s)', pe.Version, pe.Executable));
    try
        pyrun(sprintf("import sys; sys.dont_write_bytecode = True; sys.path.insert(0, r'%s')", root));
        kp = py.importlib.import_module('keypoll');
        kp.keys_down(py.list({int32(27)}));
        report(true, 'keyboard helper keypoll.py works');
    catch ME
        report(false, ['keyboard helper keypoll.py: ' ME.message]);
    end
end

% ------------------------------------------------------------ model
try
    Simulink.fileGenControl('set', 'CacheFolder', fullfile(root, 'build'), ...
        'CodeGenFolder', fullfile(root, 'build'), 'createDir', true);
    addpath(fullfile(root, 'models'));
    mdl = 'fixYawControl';
    load_system(mdl);
    feval(mdl, [], [], [], 'compile');
    feval(mdl, [], [], [], 'term');
    close_system(mdl, 0);
    report(true, 'model fixYawControl loads and compiles');
catch ME
    report(false, ['model: ' ME.message]);
end

if ok
    fprintf('\nAll good. In MATLAB, cd to the project folder and type:  fly\n');
else
    fprintf('\nSomething is missing (see FAIL lines above).\n');
end

    function report(pass, what)
        if pass
            fprintf('  [ OK ] %s\n', what);
        else
            fprintf('  [FAIL] %s\n', what);
            ok = false;
        end
    end
end
