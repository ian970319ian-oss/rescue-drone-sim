import xml.etree.ElementTree as ET, math
LAT0,LON0=22.9991090,120.2198380; R=6378137
def to_local(lat,lon):
    return (math.radians(lon-LON0)*R*math.cos(math.radians(LAT0)), math.radians(lat-LAT0)*R)
def load(path):
    t=ET.parse(path).getroot()
    nodes={n.get('id'):to_local(float(n.get('lat')),float(n.get('lon'))) for n in t.iter('node')}
    ways=[]
    for w in t.iter('way'):
        tags={x.get('k'):x.get('v') for x in w.findall('tag')}
        pts=[nodes[n.get('ref')] for n in w.findall('nd') if n.get('ref') in nodes]
        ways.append((w.get('id'),tags,pts))
    rels=[]
    for r in t.iter('relation'):
        tags={x.get('k'):x.get('v') for x in r.findall('tag')}
        mem=[(m.get('type'),m.get('ref'),m.get('role')) for m in r.findall('member')]
        rels.append((r.get('id'),tags,mem))
    return nodes,ways,rels
