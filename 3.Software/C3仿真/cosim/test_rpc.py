"""Mock only: check XML-RPC calls and power reduction without PLECS."""
import xmlrpc.client,threading
from xmlrpc.server import SimpleXMLRPCServer
from plecs_rpc import scan,summarize
from pathlib import Path

def simulate(name,opts):
    assert name=='test_rpc'
    w=opts['ModelVars']['rotor_rad_s']
    sign=1 if w>0 else -1
    assert opts['ModelVars']['iq_ref']==40*sign
    return {'Time':[i/1000 for i in range(80)],'Values':[[sign*5,w,48.,5.]]*80}

if __name__=='__main__':
    with SimpleXMLRPCServer(('127.0.0.1',0),logRequests=False) as server:
        server.register_function(lambda path:Path(path).resolve()==Path(__file__).resolve(),'plecs.load')
        server.register_function(simulate,'plecs.simulate')
        threading.Thread(target=server.serve_forever,daemon=True).start()
        try:
            with xmlrpc.client.ServerProxy('http://127.0.0.1:%d'%server.server_address[1]) as rpc:
                rows=scan(rpc.plecs,Path(__file__))
            assert len(rows)==14 and all(abs(row[-1]-78.53981634)<1e-6 for row in rows)
            print('PASS XML-RPC fixture only, both directions, 14 cases')
        finally:
            server.shutdown()
