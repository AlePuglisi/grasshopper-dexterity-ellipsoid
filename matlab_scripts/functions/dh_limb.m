function limb = dh_limb(a, alpha, d, offset, name)
%DH_LIMB Serial limb with revolute joints from standard DH parameters.
%   limb = DH_LIMB(a, alpha, d) returns a SerialLink with one revolute joint
%   per element of a, alpha, d (lengths in m, angles in rad).
%   limb = DH_LIMB(a, alpha, d, offset, name) also sets the joint offsets and
%   the name.
    if nargin < 4 || isempty(offset), offset = zeros(size(a)); end
    if nargin < 5, name = 'limb'; end
    links = cell(1, numel(a));
    for j = 1:numel(a)
        links{j} = Link('d', d(j), 'a', a(j), 'alpha', alpha(j), 'offset', offset(j));
    end
    limb = SerialLink([links{:}], 'name', name);
end
