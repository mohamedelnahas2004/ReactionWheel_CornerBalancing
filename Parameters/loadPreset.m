function [p,description] = loadPreset(name,p)
% LOADPRESET Apply named illustrative parameter presets.
if nargin<2 || isempty(p), p=defaultParameters(); end
key=lower(strrep(char(name),' ',''));
switch key
    case {'default','defaultsystem'}
        p=defaultParameters(); description='Illustrative baseline configuration.';
    case {'custom','customconfiguration'}
        description='Current manually editable parameters retained.';
    case {'lowwheelinertia','lowinertia'}
        p.mechanics.Jw=0.0012; description='Wheel inertia reduced to 0.0012 kg m^2.';
    case {'highwheelinertia','highinertia'}
        p.mechanics.Jw=0.0040; description='Wheel inertia increased to 0.0040 kg m^2.';
    case {'highfriction','friction'}
        p.mechanics.bTheta=0.08; p.mechanics.bWheel=0.004;
        description='Pivot damping 0.08 and wheel bearing damping 0.004 N m s/rad.';
    case {'lowmotortorque','lowtorque'}
        p.motor.Imax=3.0; p.motor.Tmax=0.65;
        description='Current and torque limits reduced to 3 A and 0.65 N m.';
    case {'highmotortorque','hightorque'}
        p.motor.Imax=12.0; p.motor.Tmax=2.8;
        description='Current and torque limits increased to 12 A and 2.8 N m.';
    otherwise
        error('Unknown preset "%s". Use Default, Low wheel inertia, High wheel inertia, High friction, Low motor torque or High motor torque.',name);
end
validateParameters(p);
end
