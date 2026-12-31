import { ExpressionParser } from '../src/ExpressionParser.js';

describe( 'ExpressionParser', () => {

	it.each( [
		[ '2**3', 8 ],
		[ '2**3**2', 512 ],
		[ '-2**2', - 4 ],
		[ '(-2)**2', 4 ],
		[ '2**-2', 0.25 ],
		[ '2*3**2', 18 ],
		[ '2**(1+2)', 8 ],
	] )( 'should evaluate Python exponentiation in %s.', ( expression, expected ) => {

		const parser = new ExpressionParser();
		expect( parser.parse( expression ).evaluate() ).toEqual( expected );

	} );

	it.each( [
		[ "'a**b' + 2**3", 'a**b8' ],
		[ '"a**b" + 2**3', 'a**b8' ],
		[ String.raw`'a\'**b' + 2**3`, 'a\'**b8' ],
		[ String.raw`"a\"**b" + 2**3`, 'a"**b8' ],
		[ String.raw`'a\\b' + 2**3`, 'a\\b8' ],
	] )( 'should preserve quoted strings in %s.', ( expression, expected ) => {

		const parser = new ExpressionParser();
		expect( parser.evaluate( expression ) ).toEqual( expected );

	} );

} );
